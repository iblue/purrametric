// Contour lines: lines of equal height along a direction, over the colours of the faces or over bands coloured by the
// height, with the legend of the bands. A wave between two lines shows as a bend of them, a flat place as a gap.
import { boundsExtent, CONTOUR_BANDS_CSS, cssHexColor, parseCssHexColor } from '@purrametric/viewer/api';

import { useAppState, useTranslate, useUi, useUiContext } from '../../context';
import { contourBounds, contourDistance } from '../../evaluate/contours';
import { CONTOUR_EVERY, CONTOUR_WIDTH, type ContourSettings } from '../../evaluate/settings';
import { CheckField, CountField, MeasureField, Section, SliderField } from '../../features/fields';
import { formatNumber } from '../../i18n/i18n';
import { changeEvaluateSettings } from '../../ui-store';
import { DirectionField } from './DirectionField';
import { EvaluateFrame, SegmentedField } from './EvaluateFrame';

/** The step of the width of a line, in CSS pixels: a quarter, the least change that is seen. */
const WIDTH_STEP = 0.25;

/**
 * The legend of the bands: their colours from the lowest height of the model to its highest, along a fixed direction.
 */
function BandLegend({ settings }: { readonly settings: ContourSettings }) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const bounds = useAppState(contourBounds);
  const extent = settings.along === 'view' ? null : boundsExtent(bounds, settings.direction);
  const shown = (height: number) => `${formatNumber(locale, height)} ${t('unit.mm')}`;
  return (
    <figure className="evaluate-ramp" aria-label={t('contours.legend')}>
      <div
        className="evaluate-ramp-bar"
        style={{ background: `linear-gradient(to right, ${CONTOUR_BANDS_CSS.join(', ')})` }}
      />
      <figcaption className="evaluate-ramp-marks">
        <span>{extent === null ? t('contours.far') : shown(extent.min)}</span>
        <span>{extent === null ? t('contours.near') : shown(extent.max)}</span>
      </figcaption>
    </figure>
  );
}

/** The panel of the contour lines. */
export function ContourPanel() {
  const t = useTranslate();
  const { ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const on = useUi((state) => state.faceAnalysis === 'contours');
  const settings = useUi((state) => state.evaluateSettings.contours);
  const bounds = useAppState(contourBounds);
  const distance = contourDistance(settings, bounds);
  const change = (patch: Partial<ContourSettings>) => {
    changeEvaluateSettings(ui, 'contours', patch);
    ui.setState({ faceAnalysis: 'contours' });
  };
  return (
    <EvaluateFrame
      icon="contours"
      title="command.contours"
      shown={{ shown: on, change: (shown) => ui.setState({ faceAnalysis: shown ? 'contours' : null }) }}
    >
      <SegmentedField
        label="contours.along"
        stacked
        value={settings.along}
        options={[
          { value: 'direction', label: 'contours.alongDirection' },
          { value: 'view', label: 'contours.alongView' },
        ]}
        change={(along) => change({ along })}
      />
      {settings.along === 'direction' && (
        <DirectionField
          label="contours.direction"
          value={settings.direction}
          change={(direction) => change({ direction })}
        />
      )}
      <MeasureField
        label="contours.distance"
        unit="length"
        value={distance}
        change={(set) => change({ distance: set, auto: false })}
      />
      <CheckField
        label="contours.auto"
        checked={settings.auto}
        // Leaving the automatic distance starts from it.
        change={(auto) => change({ auto, ...(auto ? {} : { distance }) })}
      />
      <MeasureField
        label="contours.offset"
        unit="length"
        range="any"
        value={settings.offset}
        change={(offset) => change({ offset })}
      />
      <Section title="contours.lines">
        <CheckField label="contours.strong" checked={settings.strong} change={(strong) => change({ strong })} />
        {settings.strong && (
          <CountField
            label="contours.every"
            value={settings.every}
            min={CONTOUR_EVERY.min}
            max={CONTOUR_EVERY.max}
            change={(every) => change({ every })}
          />
        )}
        <SliderField
          label="contours.width"
          value={settings.width}
          min={CONTOUR_WIDTH.min}
          max={CONTOUR_WIDTH.max}
          step={WIDTH_STEP}
          shown={`${formatNumber(locale, settings.width)} ${t('unit.px')}`}
          change={(width) => change({ width })}
        />
        <CheckField
          label="contours.autoColor"
          checked={settings.autoColor}
          change={(autoColor) => change({ autoColor })}
        />
        {!settings.autoColor && (
          <div className="pm-row">
            <span className="pm-label">{t('contours.color')}</span>
            <span className="pm-field">
              <input
                type="color"
                aria-label={t('contours.color')}
                value={cssHexColor(settings.color)}
                onChange={(event) => {
                  const color = parseCssHexColor(event.target.value);
                  if (color !== null) {
                    change({ color });
                  }
                }}
              />
            </span>
          </div>
        )}
      </Section>
      <Section title="contours.under">
        <CheckField label="contours.banded" checked={settings.banded} change={(banded) => change({ banded })} />
        {settings.banded && <BandLegend settings={settings} />}
      </Section>
    </EvaluateFrame>
  );
}
