// The fields of a tool of the SubD mode that take objects of the model from the 3D view: the lists of objects, the
// sections of a loft and the point on a rail. They are the selection fields of the feature pages (`SpecField`) on the
// values of the tool, so that the page shows them with the same box and a click in the view puts the object under the
// pointer into the active one. While one is active the 3D view lets the pointer pick what the field takes, and not the
// elements of the cage.
import type { NameId } from '@purrametric/protocol';
import { type App, type AppState, inputView, viewObjects } from '@purrametric/store';
import type { PickHit, PickKind } from '@purrametric/viewer/api';
import type { StoreApi } from 'zustand/vanilla';

import { nameListField, type PickedObject, type SpecField } from '../../features/feature-module';
import { pickedBody } from '../../features/feature-module';
import type { UiState } from '../../ui-store';
import { pointIds } from './tool-parts';
import { activeTool } from './tool-registry';
import { defaultValues, type ParameterSpec, sectionsOf, type SubdTool, type Values } from './tool';

/** The id of the field of one section of a list of sections: the id of the parameter and the place of the section. */
export function sectionFieldId(id: string, index: number): string {
  return `${id}:${index}`;
}

/** Whether a parameter shows for the values. */
function shown(spec: ParameterSpec, values: Values): boolean {
  return spec.visible === undefined || spec.visible(values);
}

/** The list of names a hit of the viewer stands for in a field that takes objects of the model: itself, or its body. */
function acceptObject(taken: 'object' | 'body', picks: readonly PickKind[]) {
  return (hit: PickedObject, _values: Values, state: AppState): NameId | null => {
    if (taken === 'body') {
      return pickedBody(hit, state);
    }
    return hit.kind !== 'basePlane' && hit.kind !== 'origin' && hit.kind !== 'feature' && picks.includes(hit.kind)
      ? hit.name
      : null;
  };
}

/** The field of a point picked on an object of the model: its coordinates are the hit's. */
function pointField(spec: Extract<ParameterSpec, { kind: 'point' }>): SpecField<Values> {
  const ids = pointIds(spec.id);
  return {
    id: spec.id,
    label: spec.label,
    hint: spec.hint,
    kinds: spec.picks,
    items: () => [],
    pick(values, hit) {
      if (hit.kind === 'basePlane' || hit.kind === 'origin' || hit.kind === 'feature' || hit.point === undefined) {
        return null;
      }
      if (!spec.picks.includes(hit.kind)) {
        return null;
      }
      const [x, y, z] = hit.point;
      return { ...values, [ids.x]: x, [ids.y]: y, [ids.z]: z, [ids.set]: 1 };
    },
    remove: (values) => ({ ...values, [ids.set]: 0 }),
    renamed: (values) => values,
  };
}

/**
 * The fields of a tool that take objects of the model for the values it has now, in the order of its parameters: the
 * lists of objects, one field per section of a list of sections, and the points on objects. A parameter that does not
 * show for the values has none.
 *
 * # Cost
 * O(parameters + sections).
 */
export function toolFields(tool: SubdTool, values: Values): readonly SpecField<Values>[] {
  return tool.parameters.flatMap((spec): readonly SpecField<Values>[] => {
    if (!shown(spec, values)) {
      return [];
    }
    switch (spec.kind) {
      case 'objects':
        return [
          nameListField<Values>(
            { id: spec.id, label: spec.label, hint: spec.hint, kinds: spec.picks },
            (current) => {
              const held = current[spec.id];
              return Array.isArray(held) ? held.filter((name): name is NameId => typeof name === 'number') : [];
            },
            (current, names) => ({ ...current, [spec.id]: names }),
            acceptObject(spec.takes, spec.picks),
          ),
        ];
      case 'sections':
        return sectionsOf(values, spec.id).map((_, index) =>
          nameListField<Values>(
            { id: sectionFieldId(spec.id, index), label: spec.label, hint: spec.hint, kinds: spec.picks },
            (current) => sectionsOf(current, spec.id)[index] ?? [],
            (current, names) => ({
              ...current,
              [spec.id]: sectionsOf(current, spec.id).map((section, at) => (at === index ? names : section)),
            }),
            acceptObject('object', spec.picks),
          ),
        );
      case 'point':
        return [pointField(spec)];
      case 'length':
      case 'angle':
      case 'ratio':
      case 'factor':
      case 'count':
      case 'choice':
      case 'flag':
      case 'elements':
      case 'file':
      case 'hidden':
        return [];
    }
  });
}

/** The id of the first field of a tool that takes objects, or none: the one a tool starts with active. */
export function firstFieldId(tool: SubdTool, values: Values): string | null {
  return toolFields(tool, values)[0]?.id ?? null;
}

/**
 * The values a tool starts with from the model: its defaults, with the selected objects the first list of objects of the
 * tool takes in that list, in the order of the selection, as the page of a feature starts with what is selected. The
 * selection does not say where one section of a loft ends and the next begins, so sections start empty.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(objects of the model + selected names²).
 */
export function valuesFromSelection(tool: SubdTool, state: AppState): Values {
  const values = defaultValues(tool);
  const list = tool.parameters.find((spec) => spec.kind === 'objects');
  const field = toolFields(tool, values).find(({ id }) => id === list?.id);
  if (field === undefined) {
    return values;
  }
  const objects = viewObjects(inputView(state));
  return state.selection.reduce<Values>((filled, name) => {
    const object = objects.get(name);
    const picked = object === undefined ? null : field.pick(filled, { kind: object.kind, name }, state);
    // A second Face of a Body would take the Body out again.
    return picked !== null && field.items(picked).length > field.items(filled).length ? picked : filled;
  }, values);
}

/** The field of the chosen tool that is active (see `UiState.activeField`), or none. */
export function activeField(app: App, ui: StoreApi<UiState>): SpecField<Values> | null {
  const open = app.store.getState().subd;
  const chosen = open === null ? null : activeTool(open);
  const active = ui.getState().activeField;
  if (chosen === null || active === null) {
    return null;
  }
  return toolFields(chosen.tool, chosen.state.values).find((field) => field.id === active) ?? null;
}

/** What the 3D view lets the pointer pick while a field of the chosen tool is active: its kinds; else nothing. */
export function pickableByTool(app: App, ui: StoreApi<UiState>): readonly PickKind[] {
  return activeField(app, ui)?.kinds ?? [];
}

/**
 * Puts the object under the pointer into the active field of the chosen tool, or takes it out of it (a pick toggles).
 *
 * # Errors
 * Returns false if no field is active or the hit does not fit it.
 */
export function pickIntoTool(app: App, ui: StoreApi<UiState>, hit: PickHit): boolean {
  const field = activeField(app, ui);
  const open = app.store.getState().subd;
  if (field === null || open?.tool == null || hit.kind === 'debug' || hit.kind === 'placement') {
    return false;
  }
  const picked: PickedObject = hit;
  const next = field.pick(open.tool.values, picked, app.store.getState());
  if (next === null) {
    return false;
  }
  app.actions.setSubdValues(next);
  return true;
}

/** Points the 3D view back at the cage: no field takes picks any more. */
export function leaveFields(ui: StoreApi<UiState>): void {
  ui.setState({ activeField: null });
}
