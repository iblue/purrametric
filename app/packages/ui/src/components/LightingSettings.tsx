// The lighting of the 3D view, set on the page of materials and light: the brightness, the direction and strength of the key light,
// the strength of the studio around the part, shadows and ambient occlusion. The view takes every change at once; the
// settings are kept across reloads.
import { DEFAULT_LIGHTING, type Lighting, LIGHTING_RANGES } from '@purrametric/viewer/api';

import { useTranslate, useUi, useUiContext } from '../context';
import { CheckField, SliderField } from '../features/fields';
import { formatNumber } from '../i18n/i18n';
import { changeEvaluateSettings } from '../ui-store';

/** Degrees per radian, for the directions of the light as the sliders show them. */
const DEGREES_PER_RADIAN = 180 / Math.PI;

/** The step of the sliders of directions: one degree, in radians. */
const DIRECTION_STEP = 1 / DEGREES_PER_RADIAN;

/** The step of the exposure: a tenth of a stop. */
const EXPOSURE_STEP = 0.1;

/** The step of the strengths: a twentieth. */
const STRENGTH_STEP = 0.05;

/** The settings of the lighting. */
export function LightingSettings() {
  const t = useTranslate();
  const { ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const lighting = useUi((state) => state.evaluateSettings.display.lighting);
  const set = (change: Partial<Lighting>) =>
    changeEvaluateSettings(ui, 'display', { lighting: { ...lighting, ...change } });
  const r = LIGHTING_RANGES;
  const degrees = (radians: number) => `${formatNumber(locale, Math.round(radians * DEGREES_PER_RADIAN))}°`;
  const factor = (value: number) => t('pm.factor', { factor: formatNumber(locale, value) });
  return (
    <div className="lighting-settings">
      <SliderField
        label="lighting.exposure"
        value={lighting.exposure}
        min={r.exposure.min}
        max={r.exposure.max}
        step={EXPOSURE_STEP}
        shown={t('lighting.stops', { stops: formatNumber(locale, lighting.exposure) })}
        change={(exposure) => set({ exposure })}
      />
      <SliderField
        label="lighting.keyAzimuth"
        value={lighting.keyAzimuth}
        min={r.keyAzimuth.min}
        max={r.keyAzimuth.max}
        step={DIRECTION_STEP}
        shown={degrees(lighting.keyAzimuth)}
        change={(keyAzimuth) => set({ keyAzimuth })}
      />
      <SliderField
        label="lighting.keyElevation"
        value={lighting.keyElevation}
        min={r.keyElevation.min}
        max={r.keyElevation.max}
        step={DIRECTION_STEP}
        shown={degrees(lighting.keyElevation)}
        change={(keyElevation) => set({ keyElevation })}
      />
      <SliderField
        label="lighting.keyStrength"
        value={lighting.keyStrength}
        min={r.keyStrength.min}
        max={r.keyStrength.max}
        step={STRENGTH_STEP}
        shown={factor(lighting.keyStrength)}
        change={(keyStrength) => set({ keyStrength })}
      />
      <SliderField
        label="lighting.environment"
        value={lighting.environment}
        min={r.environment.min}
        max={r.environment.max}
        step={STRENGTH_STEP}
        shown={factor(lighting.environment)}
        change={(environment) => set({ environment })}
      />
      <CheckField label="lighting.shadows" checked={lighting.shadows} change={(shadows) => set({ shadows })} />
      <CheckField
        label="lighting.ambientOcclusion"
        checked={lighting.ambientOcclusion}
        change={(ambientOcclusion) => set({ ambientOcclusion })}
      />
      <div className="evaluate-actions">
        <button type="button" className="pm-btn" onClick={() => set(DEFAULT_LIGHTING)}>
          {t('lighting.reset')}
        </button>
      </div>
    </div>
  );
}
