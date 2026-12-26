// The section of the page of the SubD mode for the handle on the selection: the space it stands in, how softly it moves,
// and the way to a drag given by values, which is the tool Transform with these settings.
import { useCommandContext } from '../../components/use-commands';
import { useTranslate, useUi, useUiContext } from '../../context';
import {
  ChoiceField,
  type ChoiceOption,
  CountField,
  MeasureField,
  NamedChoiceField,
  Section,
} from '../../features/fields';
import { Icon } from '../../icons';
import { type HandleSettings, type HandleSpace, isSoft, type Softness } from './handle-settings';
import { startTool, toolEnabled } from './tool-run';
import { DEFAULT_REACH, DEFAULT_RINGS, RINGS_MAX, TRANSFORM_TOOL } from './tools-shape';

/** The spaces in the order the page lists them: the one the handle starts with first. */
const SPACES: readonly ChoiceOption<HandleSpace>[] = [
  { value: 'normal', label: 'subd.option.space.normal' },
  { value: 'world', label: 'subd.option.space.world' },
  { value: 'view', label: 'subd.option.space.view' },
  { value: 'selection', label: 'subd.option.space.selection' },
];

const REACHES: readonly ChoiceOption<Softness['reach']>[] = [
  { value: 'rings', label: 'subd.option.reach.rings' },
  { value: 'length', label: 'subd.option.reach.length' },
];

const FALLOFFS: readonly ChoiceOption<Softness['falloff']>[] = [
  { value: 'smooth', label: 'subd.option.falloff.smooth' },
  { value: 'linear', label: 'subd.option.falloff.linear' },
  { value: 'bulge', label: 'subd.option.falloff.bulge' },
];

/**
 * How softly the handle moves: one amount, 0 for not at all, always in sight; how it is given and how it falls off show
 * once there is something to say about them.
 */
function SoftnessFields({ settings }: { readonly settings: HandleSettings }) {
  const { ui } = useUiContext();
  const { softness } = settings;
  const change = (changed: Partial<Softness>) =>
    ui.setState({ handleSettings: { ...settings, softness: { ...softness, ...changed } } });
  /** Gives the amount the other way, at the amount set last that way, or at the one a tool starts with. */
  const giveAs = (reach: Softness['reach']) =>
    change({ reach, rings: softness.rings || DEFAULT_RINGS, length: softness.length || DEFAULT_REACH });
  return (
    <>
      {softness.reach === 'rings' ? (
        <CountField
          label="subd.handle.softness"
          value={softness.rings}
          min={0}
          max={RINGS_MAX}
          change={(rings) => change({ rings })}
        />
      ) : (
        <MeasureField
          label="subd.handle.softness"
          unit="length"
          value={softness.length}
          range="nonNegative"
          change={(length) => change({ length })}
        />
      )}
      {(isSoft(softness) || softness.reach === 'length') && (
        <>
          <ChoiceField label="subd.param.reach" value={softness.reach} options={REACHES} change={giveAs} />
          <ChoiceField
            label="subd.param.falloff"
            value={softness.falloff}
            options={FALLOFFS}
            change={(falloff) => change({ falloff })}
          />
        </>
      )}
    </>
  );
}

/**
 * The settings of the handle on the selection, and the button that moves, turns and scales by typed values.
 *
 * # Preconditions
 * Something of the open cage is selected and no tool is chosen.
 */
export function HandleSection() {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  const { state } = useCommandContext();
  const settings = useUi((uiState) => uiState.handleSettings);
  return (
    <Section title="subd.handle" icon="transform">
      <NamedChoiceField
        label="subd.param.space"
        value={settings.space}
        options={SPACES}
        change={(space) => ui.setState({ handleSettings: { ...settings, space } })}
      />
      <SoftnessFields settings={settings} />
      <div className="pm-buttons">
        <button
          type="button"
          className="pm-btn"
          title={t('subd.handle.byValuesTip')}
          disabled={!toolEnabled(state, TRANSFORM_TOOL)}
          onClick={() => void startTool(app, ui, TRANSFORM_TOOL)}
        >
          <Icon name="transform" />
          {t('subd.handle.byValues')}
        </button>
      </div>
      <div className="pm-note">{t('subd.handle.hint')}</div>
    </Section>
  );
}
