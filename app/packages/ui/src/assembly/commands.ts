// The commands of an assembly: those of the tab Assembly, of the menu of a component, of the pages of the assembly and
// of a part edited in context. They act on the selection, which in an assembly that is the model holds names of the
// root (its components, mates, patterns, mirrors, exploded views and their steps), and send the assembly's requests
// through the store; none talks to the kernel itself or computes a pose.
import type {
  AssemblyRequest,
  AssemblyView,
  MateView,
  NameId,
  OccurrenceReferenceView,
  OccurrenceView,
  Revived,
} from '@purrametric/protocol';
import {
  type App,
  type AppState,
  contentHash,
  definitionOf,
  documentReady,
  modelAssembly,
  partName,
  topOccurrences,
} from '@purrametric/store';

import type { StoreApi } from 'zustand/vanilla';

import {
  type Command,
  command,
  type CommandContext,
  DELETE_KEY,
  ENTER_KEY,
  entriesTaken,
  ESCAPE_KEY,
  key,
  SEPARATOR,
} from '../commands/command';
import { type CommandPanel, panel } from '../commands/panel';
import { firstFreeName } from '../free-name';
import type { UiState } from '../ui-store';
import { newInterferencePage } from './interference';
import { definitionText, occurrenceText } from './labels';
import { mateDraft, matePage, newMate } from './mate-draft';
import {
  cancelAssemblyPage,
  closeAssemblyPage,
  newCircularPattern,
  newLinearPattern,
  openAssemblyPage,
  pageComplete,
  pageRequest,
} from './pages';
import { placedOccurrence } from './shown';

/**
 * Whether the assembly is the model: the kernel is ready, and the session holds an assembly that is not edited in
 * context, with no page open.
 *
 * # Preconditions
 * None.
 */
export function inAssembly({ state }: CommandContext): boolean {
  return documentReady(state) && state.mode.kind === 'model' && modelAssembly(state.assembly) !== null;
}

/** Whether a part of the assembly is edited in context and no sketch, cage or page is open. */
function inContext({ state }: CommandContext): boolean {
  return documentReady(state) && state.mode.kind === 'model' && (state.assembly?.view.editing ?? null) !== null;
}

/**
 * The members of the root the selection holds, in the order of the tree: components, instances of patterns and mirror
 * images, each as its occurrence at the top; none while the assembly is not the model.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(occurrences + selection).
 */
export function selectedMembers(state: AppState): readonly Revived<OccurrenceView>[] {
  const assembly = modelAssembly(state.assembly);
  if (assembly === null) {
    return [];
  }
  const selected = new Set(state.selection);
  return topOccurrences(assembly.view).filter((occurrence) => selected.has(occurrence.path[0] ?? -1));
}

/** The components the user placed among the selected members: those the menu of a component acts on. */
function selectedComponents(state: AppState): readonly Revived<OccurrenceView>[] {
  return selectedMembers(state).filter((occurrence) => occurrence.origin.type === 'component');
}

/**
 * The one component selected, or none if not exactly one is (or the assembly is not the model).
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(occurrences + selection).
 */
export function soleComponent(state: AppState): Revived<OccurrenceView> | null {
  const [only, ...more] = selectedComponents(state);
  return only !== undefined && more.length === 0 ? only : null;
}

/** The one component selected if its definition is a part (not an assembly, not a mirror image), else none. */
function solePart(state: AppState): Revived<OccurrenceView> | null {
  const only = soleComponent(state);
  const view = state.assembly?.view;
  return only !== null && view !== undefined && definitionOf(view, only.definition)?.kind.type === 'part' ? only : null;
}

/** The name of a top occurrence: the component of the root it is. */
function memberName(occurrence: Revived<OccurrenceView>): NameId {
  const [name] = occurrence.path;
  if (name === undefined) {
    throw new Error('an occurrence has a path of at least one component');
  }
  return name;
}

/** Sends `request` for every selected component that `wanted` picks, one after the other. */
async function eachComponent(
  { app, state }: CommandContext,
  wanted: (occurrence: Revived<OccurrenceView>) => boolean,
  request: (component: NameId) => Revived<AssemblyRequest>,
): Promise<void> {
  for (const occurrence of selectedComponents(state).filter(wanted)) {
    // One after the other: each request is made on the assembly the one before left.
    // oxlint-disable-next-line eslint/no-await-in-loop
    if (!(await app.actions.assemblyRequest(request(memberName(occurrence))))) {
      return;
    }
  }
}

/** A command of the menu of a component that sets one of its flags on the selected components that lack it. */
function flagCommand(
  look: Pick<Command, 'id' | 'icon' | 'label' | 'tip'>,
  has: (occurrence: Revived<OccurrenceView>) => boolean,
  setting: Pick<Revived<AssemblyRequest & { type: 'setComponent' }>, 'fixed' | 'suppressed' | 'hidden'>,
): Command {
  return command({
    ...look,
    enabled: (context) => inAssembly(context) && selectedComponents(context.state).some((o) => !has(o)),
    run: (context) =>
      void eachComponent(
        context,
        (occurrence) => !has(occurrence),
        (component) => ({ type: 'setComponent', component, look: null, quality: null, ...setting }),
      ),
  });
}

/** The label of a new component: the first `Part n` no definition of the assembly has. */
function newComponentLabel({ state, t }: CommandContext): string {
  const taken = new Set(state.assembly?.view.definitions.map((definition) => definition.label));
  return firstFreeName(taken, (number) => t('asm.newComponent.label', { number }));
}

/** The selected names of the root that are no members: patterns, mirrors, exploded views and their steps. */
function selectedObjects(state: AppState): readonly NameId[] {
  const view = modelAssembly(state.assembly)?.view;
  if (view === undefined) {
    return [];
  }
  const objects = new Set<NameId>();
  for (const { name } of [...view.patterns, ...view.mirrors]) {
    objects.add(name);
  }
  for (const explode of view.explodes) {
    objects.add(explode.name);
    for (const step of explode.steps) {
      objects.add(step.name);
    }
  }
  return state.selection.filter((name) => objects.has(name));
}

/**
 * The selected objects that Delete deletes one by one: those `selectedObjects` gives, but the steps of a selected
 * exploded view, which go with it.
 */
function deletedObjects(state: AppState): readonly NameId[] {
  const view = modelAssembly(state.assembly)?.view;
  const selected = selectedObjects(state);
  const going = new Set<NameId>();
  for (const explode of view?.explodes ?? []) {
    if (selected.includes(explode.name)) {
      for (const step of explode.steps) {
        going.add(step.name);
      }
    }
  }
  return selected.filter((name) => !going.has(name));
}

/** The selected mates of the assembly that is the model. */
function selectedMates(state: AppState): readonly Revived<MateView>[] {
  const view = modelAssembly(state.assembly)?.view;
  return view === undefined ? [] : view.mates.filter((mate) => state.selection.includes(mate.name));
}

/**
 * Deletes the selected components, the mates that refer to them too if `withMates`, then the selected mates (those
 * that went with their components no longer among them), and then each selected pattern, mirror, exploded view or
 * step.
 */
async function deleteSelection({ app, state }: CommandContext, withMates: boolean): Promise<void> {
  const components = selectedComponents(state).map(memberName);
  const mates = selectedMates(state).map((mate) => mate.name);
  const objects = deletedObjects(state);
  app.actions.select([]);
  if (
    components.length > 0 &&
    !(await app.actions.assemblyRequest({ type: 'deleteComponents', components, withMates, quality: null }))
  ) {
    return;
  }
  const left = new Set(app.store.getState().assembly?.view.mates.map((mate) => mate.name));
  const deleted = mates.filter((mate) => left.has(mate));
  if (
    deleted.length > 0 &&
    !(await app.actions.assemblyRequest({ type: 'deleteMates', mates: deleted, quality: null }))
  ) {
    return;
  }
  for (const name of objects) {
    // One after the other: each object is deleted from the assembly the deletion before left.
    // oxlint-disable-next-line eslint/no-await-in-loop
    if (!(await app.actions.assemblyRequest({ type: 'deleteAssemblyObject', name, quality: null }))) {
      return;
    }
  }
}

/**
 * Opens the page of the pattern, the mirror, the mate or the exploded view `name` of the assembly; whether it is one.
 *
 * # Preconditions
 * As `AppActions.openAssemblyPage`.
 */
export function openObjectPage(app: App, ui: StoreApi<UiState>, view: Revived<AssemblyView>, name: NameId): boolean {
  const mate = view.mates.find((candidate) => candidate.name === name);
  if (mate !== undefined) {
    openAssemblyPage(app, ui, matePage(name, mateDraft(mate.spec)));
    return true;
  }
  const pattern = view.patterns.find((candidate) => candidate.name === name);
  if (pattern !== undefined) {
    openAssemblyPage(app, ui, { kind: 'pattern', target: name, spec: pattern.spec });
    return true;
  }
  const mirror = view.mirrors.find((candidate) => candidate.name === name);
  if (mirror !== undefined) {
    openAssemblyPage(app, ui, { kind: 'mirror', target: name, seeds: mirror.spec.seeds, plane: mirror.spec.plane });
    return true;
  }
  if (view.explodes.some((explode) => explode.name === name)) {
    openAssemblyPage(app, ui, { kind: 'explode', view: name, moved: [] });
    return true;
  }
  return false;
}

/** Opens the page of the one selected pattern, mirror, mate or exploded view; whether one was selected. */
function editSelectedObject({ app, ui, state }: CommandContext): boolean {
  const view = modelAssembly(state.assembly)?.view;
  const name = editableObject(state);
  return view !== undefined && name !== null && openObjectPage(app, ui, view, name);
}

/** The one selected pattern, mirror, mate or exploded view, which Edit opens; none unless exactly one is selected. */
function editableObject(state: AppState): NameId | null {
  const view = modelAssembly(state.assembly)?.view;
  const [name, ...more] = [...selectedObjects(state), ...selectedMates(state).map((mate) => mate.name)];
  if (view === undefined || name === undefined || more.length > 0) {
    return null;
  }
  const editable = [...view.patterns, ...view.mirrors, ...view.mates, ...view.explodes].some(
    (object) => object.name === name,
  );
  return editable ? name : null;
}

/** Sends a suppression of `suppressed` for every selected mate that does not have it, one after the other. */
async function suppressMates({ app, state }: CommandContext, suppressed: boolean): Promise<void> {
  for (const mate of selectedMates(state).filter((selected) => selected.suppressed !== suppressed)) {
    // One after the other: each request is made on the assembly the one before left.
    // oxlint-disable-next-line eslint/no-await-in-loop
    if (!(await app.actions.assemblyRequest({ type: 'suppressMate', mate: mate.name, suppressed, quality: null }))) {
      return;
    }
  }
}

/** Adds an exploded view, shows it and opens its page, whose Cancel takes the view back. */
async function addExplodedView({ app, ui }: CommandContext): Promise<void> {
  if (!(await app.actions.assemblyRequest({ type: 'addExplodedView', quality: null }))) {
    return;
  }
  const added = app.store.getState().assembly?.view.explodes.at(-1);
  if (added === undefined) {
    return;
  }
  await app.actions.assemblyRequest({ type: 'showExploded', view: added.name, quality: null });
  openAssemblyPage(app, ui, { kind: 'explode', view: added.name, moved: [] }, 1);
}

/** Opens the part of the one selected component in place of the assembly, after the user agreed. */
async function openComponentPart({ app, state, environment, t }: CommandContext): Promise<void> {
  const component = solePart(state);
  const view = state.assembly?.view;
  const definition = component === null || view === undefined ? null : definitionOf(view, component.definition);
  if (definition === null || !environment.confirm(t('confirm.openComponentPart'))) {
    return;
  }
  const content = await app.actions.exportDefinition(definition.id);
  if (content !== null) {
    await app.actions.openPart(content, partName(definition.source?.library ?? definition.label));
  }
}

/** Takes the version of the library entry the one selected component's definition was inserted from. */
async function updateFromLibrary({ app, state }: CommandContext): Promise<void> {
  const component = soleComponent(state);
  const view = state.assembly?.view;
  const definition = component === null || view === undefined ? null : definitionOf(view, component.definition);
  if (definition?.source == null) {
    return;
  }
  const content = await app.actions.loadStored(definition.source.library);
  if (content !== null) {
    await app.actions.assemblyRequest({
      type: 'updateFromLibrary',
      definition: definition.id,
      content,
      hash: contentHash(content),
      quality: null,
    });
  }
}

/** The definition the command Update In-Context References updates: the one edited, or the selected component's. */
function inContextDefinition(context: CommandContext): number | null {
  const editing = context.state.assembly?.view.editing ?? null;
  if (editing !== null) {
    return inContext(context) ? editing.definition : null;
  }
  return inAssembly(context) ? (solePart(context.state)?.definition ?? null) : null;
}

/** Sends what the open page asks of the kernel, and closes the page once the kernel did it. */
async function applyPage({ app, ui, state }: CommandContext): Promise<void> {
  const request = state.mode.kind === 'assembly' ? pageRequest(state.mode.page) : null;
  if (request === null || (await app.actions.assemblyRequest(request))) {
    closeAssemblyPage(app, ui);
  }
}

/** Whether a page of the assembly is open. */
function onAssemblyPage({ state }: CommandContext): boolean {
  return state.mode.kind === 'assembly';
}

/** The commands of an assembly. */
export const ASSEMBLY_COMMANDS: readonly Command[] = [
  command({
    id: 'newAssembly',
    icon: 'newAssembly',
    label: 'command.newAssembly',
    tip: 'tip.newAssembly',
    enabled: ({ state }) => documentReady(state) && state.mode.kind === 'model',
    run({ app, environment, t }) {
      if (environment.confirm(t('confirm.newAssembly'))) {
        void app.actions.newAssembly(t('asm.newAssembly.label'));
      }
    },
  }),
  command({
    id: 'insertComponent',
    icon: 'insertComponent',
    label: 'command.insertComponent',
    tip: 'tip.insertComponent',
    enabled: inAssembly,
    run: ({ app, ui }) => openAssemblyPage(app, ui, { kind: 'insert', source: null }),
  }),
  command({
    id: 'newComponent',
    icon: 'newComponent',
    label: 'command.newComponent',
    tip: 'tip.newComponent',
    enabled: inAssembly,
    run: (context) =>
      void context.app.actions.assemblyRequest({
        type: 'newComponent',
        label: newComponentLabel(context),
        at: [0, 0, 0],
        quality: null,
      }),
  }),
  command({
    id: 'editInContext',
    icon: 'editInContext',
    label: 'command.editInContext',
    tip: 'tip.editInContext',
    enabled: (context) => inAssembly(context) && solePart(context.state) !== null,
    run({ app, state }) {
      const component = solePart(state);
      if (component !== null) {
        void app.actions.assemblyRequest({ type: 'editInContext', path: component.path, quality: null });
      }
    },
  }),
  command({
    id: 'exitInContext',
    icon: 'exitInContext',
    label: 'command.exitInContext',
    tip: 'tip.exitInContext',
    enabled: inContext,
    run: ({ app }) => void app.actions.assemblyRequest({ type: 'exitInContext', quality: null }),
  }),
  command({
    id: 'updateInContext',
    icon: 'updateInContext',
    label: 'asm.menu.updateInContext',
    tip: 'tip.updateInContext',
    enabled: (context) => inContextDefinition(context) !== null,
    run(context) {
      const definition = inContextDefinition(context);
      if (definition !== null) {
        void context.app.actions.assemblyRequest({ type: 'updateInContext', definition, quality: null });
      }
    },
  }),
  command({
    id: 'inContextPlane',
    icon: 'plane',
    label: 'command.inContextPlane',
    tip: 'tip.inContextPlane',
    enabled: (context) => inContext(context) && (context.uiState.menu?.occurrence ?? null) !== null,
    run({ app, uiState }) {
      const source = uiState.menu?.occurrence ?? null;
      if (source !== null) {
        void app.actions.assemblyRequest({ type: 'addInContextPlane', source, quality: null });
      }
    },
  }),
  command({
    id: 'componentLinearPattern',
    icon: 'componentLinearPattern',
    label: 'token.LinearPattern',
    searchLabel: 'token.ComponentLinearPattern',
    tip: 'tip.componentLinearPattern',
    enabled: inAssembly,
    run: ({ app, ui, state }) =>
      openAssemblyPage(app, ui, {
        kind: 'pattern',
        target: null,
        spec: newLinearPattern(selectedComponents(state).map(memberName)),
      }),
  }),
  command({
    id: 'componentCircularPattern',
    icon: 'componentCircularPattern',
    label: 'token.CircularPattern',
    searchLabel: 'token.ComponentCircularPattern',
    tip: 'tip.componentCircularPattern',
    enabled: inAssembly,
    run: ({ app, ui, state }) =>
      openAssemblyPage(app, ui, {
        kind: 'pattern',
        target: null,
        spec: newCircularPattern(selectedComponents(state).map(memberName)),
      }),
  }),
  command({
    id: 'mirrorComponents',
    icon: 'mirrorComponents',
    label: 'command.mirrorComponents',
    tip: 'tip.mirrorComponents',
    enabled: inAssembly,
    run: ({ app, ui, state }) =>
      openAssemblyPage(app, ui, {
        kind: 'mirror',
        target: null,
        seeds: selectedComponents(state).map(memberName),
        plane: null,
      }),
  }),
  command({
    id: 'moveComponent',
    icon: 'moveComponent',
    label: 'command.moveComponent',
    tip: 'tip.moveComponent',
    enabled: inAssembly,
    run: ({ app, ui, state }) => {
      const component = soleComponent(state);
      openAssemblyPage(app, ui, { kind: 'move', component: component === null ? null : memberName(component) });
    },
  }),
  command({
    id: 'explodedView',
    icon: 'explodedView',
    label: 'command.explodedView',
    tip: 'tip.explodedView',
    enabled: inAssembly,
    run: (context) => void addExplodedView(context),
  }),
  command({
    id: 'bom',
    icon: 'bom',
    label: 'command.bom',
    tip: 'tip.bom',
    enabled: inAssembly,
    run: ({ ui }) => ui.setState({ partDialog: { kind: 'bom' } }),
  }),
  command({
    id: 'assemblyInterference',
    icon: 'interference',
    label: 'command.interference',
    tip: 'tip.interference',
    enabled: inAssembly,
    run: ({ app, ui, state }) => openAssemblyPage(app, ui, newInterferencePage(selectedMembers(state).map(memberName))),
  }),
  flagCommand({ id: 'fixComponent', icon: 'fix', label: 'asm.menu.fix', tip: 'tip.fixComponent' }, (o) => o.fixed, {
    fixed: true,
    suppressed: null,
    hidden: null,
  }),
  flagCommand(
    { id: 'floatComponent', icon: 'floatComponent', label: 'asm.menu.float', tip: 'tip.floatComponent' },
    (o) => !o.fixed,
    { fixed: false, suppressed: null, hidden: null },
  ),
  flagCommand(
    { id: 'suppressComponent', icon: 'suppress', label: 'asm.menu.suppress', tip: 'tip.suppressComponent' },
    (o) => o.suppressed,
    { fixed: null, suppressed: true, hidden: null },
  ),
  flagCommand(
    { id: 'unsuppressComponent', icon: 'unsuppress', label: 'asm.menu.unsuppress', tip: 'tip.unsuppressComponent' },
    (o) => !o.suppressed,
    { fixed: null, suppressed: false, hidden: null },
  ),
  flagCommand(
    { id: 'hideComponent', icon: 'hide', label: 'asm.menu.hide', tip: 'tip.hideComponent' },
    (o) => o.hidden,
    { fixed: null, suppressed: null, hidden: true },
  ),
  flagCommand(
    { id: 'showComponent', icon: 'show', label: 'asm.menu.show', tip: 'tip.showComponent' },
    (o) => !o.hidden,
    { fixed: null, suppressed: null, hidden: false },
  ),
  command({
    id: 'copyComponent',
    icon: 'copyComponent',
    label: 'asm.menu.copy',
    tip: 'tip.copyComponent',
    enabled: (context) => inAssembly(context) && soleComponent(context.state) !== null,
    run({ app, ui, state, t }) {
      const component = soleComponent(state);
      const view = state.assembly?.view;
      const definition = component === null || view === undefined ? null : definitionOf(view, component.definition);
      if (definition !== null) {
        openAssemblyPage(app, ui, {
          kind: 'insert',
          source: { source: { type: 'existing', definition: definition.id }, label: definitionText(definition, t) },
        });
      }
    },
  }),
  command({
    id: 'makeIndependent',
    icon: 'makeIndependent',
    label: 'asm.menu.makeIndependent',
    tip: 'tip.makeIndependent',
    enabled: (context) => inAssembly(context) && soleComponent(context.state) !== null,
    run({ app, state }) {
      const component = soleComponent(state);
      if (component !== null) {
        void app.actions.assemblyRequest({ type: 'makeIndependent', component: memberName(component), quality: null });
      }
    },
  }),
  command({
    id: 'replacePart',
    icon: 'replacePart',
    label: 'asm.menu.replace',
    tip: 'tip.replacePart',
    enabled: (context) => inAssembly(context) && soleComponent(context.state) !== null,
    run({ app, ui, state }) {
      const component = soleComponent(state);
      if (component !== null) {
        openAssemblyPage(app, ui, { kind: 'replace', component: memberName(component), source: null });
      }
    },
  }),
  command({
    id: 'openComponentPart',
    icon: 'open',
    label: 'asm.menu.open',
    tip: 'tip.openComponentPart',
    enabled: (context) => inAssembly(context) && solePart(context.state) !== null,
    run: (context) => void openComponentPart(context),
  }),
  command({
    id: 'updateFromLibrary',
    icon: 'updateFromLibrary',
    label: 'asm.menu.updateFromLibrary',
    tip: 'tip.updateFromLibrary',
    enabled: (context) => {
      const component = inAssembly(context) ? soleComponent(context.state) : null;
      const view = context.state.assembly?.view;
      return component !== null && view !== undefined && definitionOf(view, component.definition)?.source != null;
    },
    run: (context) => void updateFromLibrary(context),
  }),
  command({
    id: 'editAssemblyObject',
    icon: 'edit',
    label: 'command.editAssemblyObject',
    tip: 'tip.editAssemblyObject',
    enabled: (context) => inAssembly(context) && editableObject(context.state) !== null,
    run: (context) => void editSelectedObject(context),
  }),
  command({
    id: 'mate',
    icon: 'mateCoincident',
    label: 'command.mate',
    tip: 'tip.mate',
    enabled: inAssembly,
    run: ({ app, ui }) => openAssemblyPage(app, ui, matePage(null, newMate())),
  }),
  command({
    id: 'suppressMate',
    icon: 'suppress',
    label: 'asm.menu.suppress',
    tip: 'tip.suppressMate',
    enabled: (context) => inAssembly(context) && selectedMates(context.state).some((mate) => !mate.suppressed),
    run: (context) => void suppressMates(context, true),
  }),
  command({
    id: 'unsuppressMate',
    icon: 'unsuppress',
    label: 'asm.menu.unsuppress',
    tip: 'tip.unsuppressMate',
    enabled: (context) => inAssembly(context) && selectedMates(context.state).some((mate) => mate.suppressed),
    run: (context) => void suppressMates(context, false),
  }),
  command({
    id: 'deleteAssemblySelection',
    icon: 'trash',
    label: 'asm.menu.delete',
    tip: 'tip.deleteAssemblySelection',
    shortcut: key(DELETE_KEY),
    enabled: (context) =>
      inAssembly(context) &&
      (selectedComponents(context.state).length > 0 ||
        selectedMates(context.state).length > 0 ||
        selectedObjects(context.state).length > 0),
    run: (context) => void deleteSelection(context, false),
  }),
  command({
    id: 'deleteWithMates',
    icon: 'trash',
    label: 'asm.menu.deleteWithMates',
    tip: 'tip.deleteWithMates',
    enabled: (context) => inAssembly(context) && selectedComponents(context.state).length > 0,
    run: (context) => void deleteSelection(context, true),
  }),
  command({
    id: 'applyAssemblyPage',
    icon: 'ok',
    label: 'common.ok',
    tip: 'tip.applyAssemblyPage',
    shortcut: key(ENTER_KEY),
    enabled: ({ state, uiState }) =>
      state.mode.kind === 'assembly' && pageComplete(state.mode.page) && entriesTaken(uiState),
    run: (context) => void applyPage(context),
  }),
  command({
    id: 'closeAssemblyPage',
    icon: 'cancel',
    label: 'common.cancel',
    tip: 'tip.closeAssemblyPage',
    shortcut: key(ESCAPE_KEY),
    enabled: onAssemblyPage,
    run: ({ app, ui }) => void cancelAssemblyPage(app, ui),
  }),
];

/** The panels of the tab Assembly. */
export const ASSEMBLY_TAB_PANELS: readonly CommandPanel[] = [
  panel({
    id: 'components',
    label: 'panel.components',
    sections: [['insertComponent', 'newComponent', 'editInContext']],
    promoted: ['insertComponent', 'newComponent', 'editInContext'],
  }),
  panel({
    id: 'patterns',
    label: 'panel.componentPatterns',
    sections: [['componentLinearPattern', 'componentCircularPattern', 'mirrorComponents']],
    promoted: ['componentLinearPattern', 'componentCircularPattern', 'mirrorComponents'],
  }),
  panel({
    id: 'motion',
    label: 'panel.componentMotion',
    sections: [['mate', 'moveComponent', 'explodedView']],
    promoted: ['mate', 'moveComponent', 'explodedView'],
  }),
  panel({
    id: 'tools',
    label: 'panel.tools',
    sections: [['bom', 'assemblyInterference']],
    promoted: ['bom', 'assemblyInterference'],
  }),
];

/** The menu of a component, in the tree and in the 3D view. */
export const COMPONENT_MENU: readonly string[] = [
  'editInContext',
  'updateInContext',
  SEPARATOR,
  'fixComponent',
  'floatComponent',
  'suppressComponent',
  'unsuppressComponent',
  'hideComponent',
  'showComponent',
  SEPARATOR,
  'copyComponent',
  'makeIndependent',
  'replacePart',
  'openComponentPart',
  'updateFromLibrary',
  SEPARATOR,
  'deleteAssemblySelection',
  'deleteWithMates',
];

/** The menu of a pattern, a mirror or an exploded view in the tree, and of a step of an exploded view. */
export const ASSEMBLY_OBJECT_MENU: readonly string[] = ['editAssemblyObject', SEPARATOR, 'deleteAssemblySelection'];

/** The menu of a mate in the tree. */
export const MATE_MENU: readonly string[] = [
  'editAssemblyObject',
  'suppressMate',
  'unsuppressMate',
  SEPARATOR,
  'deleteAssemblySelection',
];

/** The menu of a face of another component in the 3D view while a part is edited in context. */
export const CONTEXT_FACE_MENU: readonly string[] = ['inContextPlane'];

/** What the context menu of the 3D view offers on a placement of the assembly. */
export interface PlacementMenu {
  readonly commands: readonly string[];
  /** The face of another component the menu acts on while a part is edited in context. */
  readonly occurrence: Revived<OccurrenceReferenceView> | null;
}

/**
 * What the context menu of the 3D view offers on the face `face` of the placement `placement`: on a component of the
 * assembly that is the model the menu of a component, which acts on the selection, so the component becomes it unless
 * the selection holds it; on the context around a part edited in context the menu of a face of another component, with
 * the face as the reference it offers. None if the placement is neither.
 *
 * # Preconditions
 * The viewer shows `shownAssembly` of the assembly the store holds, and the mode is the model.
 */
export function placementMenu(app: App, placement: number, face: NameId): PlacementMenu | null {
  const { assembly, selection } = app.store.getState();
  const occurrence = assembly === null ? null : placedOccurrence(assembly, placement);
  if (assembly === null || occurrence === null) {
    return null;
  }
  if (assembly.view.editing !== null) {
    return { commands: CONTEXT_FACE_MENU, occurrence: { path: occurrence.path, reference: face } };
  }
  const member = memberName(occurrence);
  if (!selection.includes(member)) {
    app.actions.select([member]);
  }
  return { commands: COMPONENT_MENU, occurrence: null };
}

/**
 * The text of the component `name` of the root, for the pages; none if the assembly has no such component.
 *
 * # Preconditions
 * None.
 */
export function componentText(context: Pick<CommandContext, 'state' | 't'>, name: NameId): string | null {
  const view = context.state.assembly?.view;
  const occurrence = view?.occurrences.find((candidate) => candidate.path.length === 1 && candidate.path[0] === name);
  return view === undefined || occurrence === undefined ? null : occurrenceText(view, occurrence, context.t);
}
