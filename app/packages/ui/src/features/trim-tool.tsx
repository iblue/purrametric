// The tool of a feature that trims or cuts bodies at it, bodies or a plane, and the side of it that remains: the part
// the trim surface and the cut with surface feature share. The tool has one field on the page, whatever its kind: a
// base plane or a construction plane picked into it is the plane, and a face stands for its body or, once the tool is
// a plane, for the plane it lies in.
import type { TrimKeep } from '@purrametric/protocol';

import type { MessageKey } from '../i18n/i18n';
import { ChoiceField, type ChoiceOption, SelectionBox } from './fields';
import { nameListField, pickedBody, type SpecField, type SpecOf } from './feature-module';
import { DEFAULT_PLANE_CHOICE, pickedChoice, planeChoiceField } from './plane-choice';

/** The tool of the parameters of a feature that trims or cuts at it, as the parameters hold it. */
type TrimTool = SpecOf<'trimSurface'>['tool'];

/** Parameters with a tool and the side of it that remains. */
export interface WithTrimTool {
  readonly tool: TrimTool;
  readonly keep: TrimKeep;
}

/** What a feature is made at: bodies or a plane. */
export type ToolKind = TrimTool['type'];

/** The texts of the fields of a tool, as the feature names its tool. */
export interface TrimToolTexts {
  /** The label of the choice of the kind of the tool. */
  readonly kind: MessageKey;
  /** The label of the field of the bodies. */
  readonly bodies: MessageKey;
  /** The hint of the field of the bodies. */
  readonly bodiesHint: MessageKey;
  /** The label of the field of the plane. */
  readonly plane: MessageKey;
}

/** The fields of the tool of a feature with parameters of type `S`. */
export interface TrimToolFields<S extends WithTrimTool> {
  /** The field of the bodies, which takes a plane picked into it as the tool. */
  readonly bodies: SpecField<S>;
  /** The field of the plane. */
  readonly plane: SpecField<S>;
  /** The field of the tool of the parameters: its bodies or its plane. */
  readonly of: (spec: S) => SpecField<S>;
}

/**
 * The id of the field of the tool, of either kind: the field stays the active one when the kind of the tool changes.
 */
const TOOL_FIELD = 'tool';

const TOOL_KINDS: readonly ChoiceOption<ToolKind>[] = [
  { value: 'bodies', label: 'trimTool.bodies' },
  { value: 'plane', label: 'trimTool.plane' },
];

const KEEPS: readonly ChoiceOption<TrimKeep>[] = [
  { value: 'front', label: 'trimTool.keep.front' },
  { value: 'behind', label: 'trimTool.keep.behind' },
];

/**
 * The fields of the tool of parameters of type `S`, labelled with `texts`: the bodies, solids or surfaces, each picked
 * by one of its faces, of which a base plane or a construction plane picked into the field is none but the plane the
 * tool becomes; and the plane, one base plane, planar face or construction plane.
 *
 * # Preconditions
 * None.
 */
export function trimToolFields<S extends WithTrimTool>(texts: TrimToolTexts): TrimToolFields<S> {
  const names = nameListField<S>(
    { id: TOOL_FIELD, label: texts.bodies, hint: texts.bodiesHint, kinds: ['face', 'basePlane', 'plane'] },
    (spec) => (spec.tool.type === 'bodies' ? spec.tool.bodies : []),
    (spec, bodies) => ({ ...spec, tool: { type: 'bodies', bodies } }),
    (hit, _, state) => pickedBody(hit, state),
  );
  const bodies: SpecField<S> = {
    ...names,
    pick(spec, hit, state) {
      const plane = hit.kind === 'basePlane' || hit.kind === 'plane' ? pickedChoice(hit) : null;
      return plane === null ? names.pick(spec, hit, state) : { ...spec, tool: { type: 'plane', plane } };
    },
  };
  const plane = planeChoiceField<S>(
    { id: TOOL_FIELD, label: texts.plane },
    (spec) => (spec.tool.type === 'plane' ? spec.tool.plane : DEFAULT_PLANE_CHOICE),
    (spec, choice) => ({ ...spec, tool: { type: 'plane', plane: choice } }),
  );
  return { bodies, plane, of: (spec) => (spec.tool.type === 'bodies' ? bodies : plane) };
}

/**
 * The parameters with a tool of `kind`: unchanged if the tool is of that kind already, else with no body or with the
 * default plane.
 *
 * # Preconditions
 * None.
 */
export function withToolKind<S extends WithTrimTool>(spec: S, kind: ToolKind): S {
  if (spec.tool.type === kind) {
    return spec;
  }
  return {
    ...spec,
    tool: kind === 'bodies' ? { type: 'bodies', bodies: [] } : { type: 'plane', plane: DEFAULT_PLANE_CHOICE },
  };
}

/** Whether the tool is something to trim or cut at: a plane, or at least one body. */
export function hasTool(spec: WithTrimTool): boolean {
  return spec.tool.type === 'plane' || spec.tool.bodies.length > 0;
}

/** Properties of the fields of a tool on a page. */
interface TrimToolPartProps<S extends WithTrimTool> {
  readonly spec: S;
  readonly change: (spec: S) => void;
  readonly fields: TrimToolFields<S>;
  readonly texts: TrimToolTexts;
}

/** The fields of a tool on a page: the choice of its kind, its field, and the choice of the side that remains. */
export function TrimToolPart<S extends WithTrimTool>({ spec, change, fields, texts }: TrimToolPartProps<S>) {
  return (
    <>
      <ChoiceField
        label={texts.kind}
        value={spec.tool.type}
        options={TOOL_KINDS}
        change={(kind) => change(withToolKind(spec, kind))}
      />
      <SelectionBox field={fields.of(spec)} spec={spec} change={change} />
      <ChoiceField
        label="trimTool.keep"
        value={spec.keep}
        options={KEEPS}
        change={(keep) => change({ ...spec, keep })}
      />
    </>
  );
}
