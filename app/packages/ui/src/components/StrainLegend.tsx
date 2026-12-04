// The legend of the strain tint: the ramp from no change to the largest change of the quantity shown.
import { STRAIN_RAMP_CSS } from '@purrametric/viewer/api';

import { useTranslate, useUi } from '../context';
import { strainLegendMark } from '../modes/sketch/labels';
import { useStrainTint } from './use-strain-tint';

/** The legend of the strain tint while it is shown; nothing otherwise. */
export function StrainLegend() {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const tint = useStrainTint();
  if (tint === null) {
    return null;
  }
  return (
    <figure className="strain-legend" aria-label={t('strain.legend')}>
      <figcaption>{t(`strain.legend.${tint.quantity}`)}</figcaption>
      <div
        className="evaluate-ramp-bar"
        style={{ background: `linear-gradient(to right, ${STRAIN_RAMP_CSS.join(', ')})` }}
      />
      <div className="evaluate-ramp-marks">
        <span>{t('strain.none')}</span>
        <span>{strainLegendMark(locale, tint.quantity, tint.largest)}</span>
      </div>
    </figure>
  );
}
