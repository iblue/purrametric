// The page of a tool of the SubD mode, made from its specs: a field for every parameter that shows for the values, a
// button that takes elements from the selection, one that reads a file, and the buttons that apply and end the tool. The
// preview follows the values by itself (see `followPreview`); this only changes them.
import type { Revived, SubdElement } from '@purrametric/protocol';
import type { SubdState, SubdValue } from '@purrametric/store';
import { useState } from 'react';

import { commandById } from '../../commands/registry';
import { useCommandContext } from '../../components/use-commands';
import { useTranslate, useUi, useUiContext } from '../../context';
import {
  CheckField,
  ChoiceField,
  CountField,
  MeasureField,
  Section,
  SelectionBox,
  ValueRow,
} from '../../features/fields';
import { formatMeasures } from '../../i18n/i18n';
import type { ExpressionUnit } from '../../features/expression';
import { Icon } from '../../icons';
import { messageKey } from './keys';
import { chosenOps } from './tool-run';
import { toolById } from './tool-registry';
import { sectionFieldId, toolFields } from './tool-fields';
import { pickedPoint } from './tool-parts';
import {
  elementsOf,
  meetsNeed,
  type ParameterSpec,
  sectionsOf,
  selectedElements,
  type SubdTool,
  type Values,
} from './tool';

/** The unit a parameter's field shows its value in. */
const UNITS: Readonly<Record<'length' | 'angle' | 'ratio' | 'factor', ExpressionUnit>> = {
  length: 'length',
  angle: 'angle',
  ratio: 'percent',
  factor: 'factor',
};

/** Properties of the field of a parameter. */
interface ParameterFieldProps {
  readonly spec: ParameterSpec;
  readonly values: Values;
  readonly change: (values: Readonly<Record<string, SubdValue>>) => void;
  readonly selection: readonly Revived<SubdElement>[];
  /** The tool the parameter belongs to: its fields that take objects of the model come from it. */
  readonly tool: SubdTool;
}

/** A button of the page with an icon and a label. */
function PageButton({
  onClick,
  enabled,
  label,
  icon,
}: {
  readonly onClick: () => void;
  readonly enabled: boolean;
  readonly label: string;
  readonly icon: 'ok' | 'cancel' | 'select';
}) {
  return (
    <button type="button" className="pm-btn" disabled={!enabled} onClick={onClick}>
      <Icon name={icon} />
      {label}
    </button>
  );
}

/** The field that takes elements from the selection: the button, how many it holds, and a button that clears them. */
function ElementsField({
  spec,
  values,
  change,
  selection,
}: ParameterFieldProps & { readonly spec: Extract<ParameterSpec, { kind: 'elements' }> }) {
  const t = useTranslate();
  const held = elementsOf(values, spec.id);
  const taken = selection.filter((element) => element.kind === spec.elements);
  return (
    <div className="pm-row">
      <span className="pm-label">{t(spec.label)}</span>
      <span className="pm-field">
        <button
          type="button"
          className="pm-btn"
          disabled={taken.length === 0}
          title={t(spec.hint)}
          onClick={() => change({ [spec.id]: taken })}
        >
          {t('subd.takeSelection')}
        </button>
        <span className="pm-li-value">
          {t(`subd.count.${spec.elements}.${held.length === 1 ? 'one' : 'other'}`, { count: held.length })}
        </span>
        {held.length > 0 && (
          <button
            type="button"
            className="pm-x"
            title={t('subd.clearTaken')}
            aria-label={t('subd.clearTaken')}
            onClick={() => change({ [spec.id]: [] })}
          >
            {t('pm.removeSymbol')}
          </button>
        )}
      </span>
    </div>
  );
}

/** The field that reads a file of text: the button, and the name of the file read. */
function FileField({
  spec,
  values,
  change,
}: ParameterFieldProps & { readonly spec: Extract<ParameterSpec, { kind: 'file' }> }) {
  const t = useTranslate();
  const { environment } = useUiContext();
  const [name, setName] = useState<string | null>(null);
  const text = values[spec.id];
  return (
    <div className="pm-row">
      <span className="pm-label">{t(spec.label)}</span>
      <span className="pm-field">
        <button
          type="button"
          className="pm-btn"
          title={t(spec.hint)}
          onClick={() =>
            void environment.openFile().then((opened) => {
              if (opened.kind === 'read') {
                setName(opened.name);
                change({ [spec.id]: opened.content });
              }
            })
          }
        >
          {t('subd.chooseFile')}
        </button>
        <span className="pm-li-value">
          {typeof text === 'string' && text !== '' ? (name ?? t('subd.fileRead')) : ''}
        </span>
      </span>
    </div>
  );
}

/** The box of a list of objects of the model picked in the 3D view. */
function ObjectsField({ spec, values, change, tool }: ParameterFieldProps & { readonly spec: ParameterSpec }) {
  const field = toolFields(tool, values).find((candidate) => candidate.id === spec.id);
  return field === undefined ? null : <SelectionBox field={field} spec={values} change={change} />;
}

/** The boxes of the sections of a loft, with the buttons that add a section and remove one. */
function SectionsField({
  spec,
  values,
  change,
  tool,
}: ParameterFieldProps & { readonly spec: Extract<ParameterSpec, { kind: 'sections' }> }) {
  const t = useTranslate();
  const sections = sectionsOf(values, spec.id);
  const fields = toolFields(tool, values);
  return (
    <>
      {sections.map((_, index) => {
        const field = fields.find((candidate) => candidate.id === sectionFieldId(spec.id, index));
        return field === undefined ? null : (
          <div key={field.id}>
            <SelectionBox field={field} spec={values} change={change} />
            {sections.length > spec.min && (
              <button
                type="button"
                className="pm-x"
                title={t('subd.removeSection')}
                aria-label={t('subd.removeSection')}
                onClick={() => change({ [spec.id]: sections.filter((_section, at) => at !== index) })}
              >
                {t('pm.removeSymbol')}
              </button>
            )}
          </div>
        );
      })}
      <div className="pm-buttons">
        <button type="button" className="pm-btn" onClick={() => change({ [spec.id]: [...sections, []] })}>
          {t('subd.addSection')}
        </button>
      </div>
    </>
  );
}

/** The field of a point picked on an object of the model: a box that shows the point once it is picked. */
function PointField({
  spec,
  values,
}: ParameterFieldProps & { readonly spec: Extract<ParameterSpec, { kind: 'point' }> }) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const { ui } = useUiContext();
  const active = useUi((state) => state.activeField === spec.id);
  const point = pickedPoint(values, spec.id);
  return (
    <div className="pm-selwrap">
      <div className="pm-label">{t(spec.label)}</div>
      <div
        className={`pm-selbox${active ? ' active' : ''}`}
        role="listbox"
        aria-label={t(spec.label)}
        onClick={() => ui.setState({ activeField: spec.id })}
      >
        {point === null ? (
          <div className="pm-selhint">{t(spec.hint)}</div>
        ) : (
          <div className="pm-selitem">{formatMeasures(locale, point).join(', ')}</div>
        )}
      </div>
    </div>
  );
}

/** The field of one parameter, or nothing for a parameter that does not show for the values. */
function ParameterField(props: ParameterFieldProps) {
  const { spec, values, change } = props;
  if (spec.visible !== undefined && !spec.visible(values)) {
    return null;
  }
  const value = values[spec.id];
  switch (spec.kind) {
    case 'length':
    case 'angle':
    case 'ratio':
    case 'factor':
      return typeof value === 'number' ? (
        <MeasureField
          label={spec.label}
          unit={UNITS[spec.kind]}
          range={spec.range}
          value={value}
          change={(next) => change({ [spec.id]: next })}
        />
      ) : null;
    case 'count':
      return typeof value === 'number' ? (
        <CountField
          label={spec.label}
          value={value}
          min={spec.min}
          max={spec.max}
          change={(next) => change({ [spec.id]: next })}
        />
      ) : null;
    case 'choice':
      return typeof value === 'string' ? (
        <ChoiceField
          label={spec.label}
          value={value}
          options={spec.options}
          change={(next) => change({ [spec.id]: next })}
        />
      ) : null;
    case 'flag':
      return typeof value === 'boolean' ? (
        <CheckField label={spec.label} checked={value} change={(next) => change({ [spec.id]: next })} />
      ) : null;
    case 'elements':
      return <ElementsField {...props} spec={spec} />;
    case 'file':
      return <FileField {...props} spec={spec} />;
    case 'objects':
      return <ObjectsField {...props} spec={spec} />;
    case 'sections':
      return <SectionsField {...props} spec={spec} />;
    case 'point':
      return <PointField {...props} spec={spec} />;
    case 'hidden':
      return null;
  }
}

/** The page of the tool the cage has chosen: its hint, its fields, and the buttons that apply and end it. */
export function ToolSection({
  open,
}: {
  readonly open: SubdState & { readonly tool: NonNullable<SubdState['tool']> };
}) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const context = useCommandContext();
  const { app } = useUiContext();
  const tool: SubdTool = toolById(open.tool.id);
  const selection = [...open.selection.values()];
  const met = meetsNeed(tool.needs, selectedElements(selection));
  const builds = chosenOps(context.state, open) !== null;
  const change = (values: Readonly<Record<string, SubdValue>>) => app.actions.setSubdValues(values);
  return (
    <Section title={messageKey(`subd.cmd.${tool.id}`)} icon={tool.icon}>
      <div className={`pm-note${met ? '' : ' status-under'}`}>{t(messageKey(`subd.hint.${tool.id}`))}</div>
      {tool.parameters.map((spec) => (
        <ParameterField
          key={spec.id}
          spec={spec}
          values={open.tool.values}
          change={change}
          selection={selection}
          tool={tool}
        />
      ))}
      {open.deviation !== null && (
        <ValueRow
          label="subd.deviation"
          value={`${formatMeasures(locale, [open.deviation]).join('')} ${t('unit.mm')}`}
        />
      )}
      <div className="pm-buttons">
        <PageButton
          icon="ok"
          label={t('subd.apply')}
          enabled={builds && commandById('subd.apply').enabled(context)}
          onClick={() => commandById('subd.apply').run(context)}
        />
        <PageButton
          icon="cancel"
          label={t('subd.endTool')}
          enabled
          onClick={() => commandById('subd.endTool').run(context)}
        />
      </div>
    </Section>
  );
}
