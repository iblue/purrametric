// The finite elements of a running optimization: how many there are of each size, and where the view cuts them.

import type { ElementSection, ElementSide, ElementSizeView, Revived } from '@purrametric/protocol';
import type { MarkArea, Rgba } from '@purrametric/viewer/api';

import { useAppState, useTranslate, useUi, useUiContext } from '../../context';
import { fieldNumber } from '../../evaluate/structural';
import { formatNumber, type MessageKey } from '../../i18n/i18n';
import { ChoiceField } from '../fields';

type Sizes = readonly Revived<ElementSizeView>[];

/** From the coarsest to the finest bisection. Yellow bulk recedes behind the dark blue border of the material. */
const RAMP: readonly (readonly [number, number, number])[] = [
  [0.99, 0.91, 0.53],
  [0.78, 0.88, 0.5],
  [0.47, 0.78, 0.6],
  [0.21, 0.63, 0.68],
  [0.16, 0.45, 0.67],
  [0.25, 0.25, 0.58],
  [0.24, 0.07, 0.37],
];
/** Opacity of an element with material and of an empty one. */
const SOLID = 1;
const VOID = 0.3;
/** Opacity of the shape around the section. */
export const SHELL = 0.25;

const SIDES: readonly { readonly value: ElementSide | 'none'; readonly label: MessageKey }[] = [
  { value: 'none', label: 'opt.section.none' },
  { value: 'shortest', label: 'opt.section.shortest' },
  { value: 'middle', label: 'opt.section.middle' },
  { value: 'longest', label: 'opt.section.longest' },
];
const MIDDLE = 0.5;
const SECTION_STEP = 0.01;

/** The sizes present spread over the whole ramp. A single one takes the last colour. */
function colour(sizes: Sizes, i: number): readonly [number, number, number] {
  const last = RAMP.length - 1;
  const at = sizes.length > 1 ? Math.round((i * last) / (sizes.length - 1)) : last;
  return RAMP[at] ?? [0, 0, 0];
}

/** The tiles of the section in the colours of their sizes. */
export function elementAreas(sizes: Sizes): readonly MarkArea[] {
  return sizes.flatMap(({ solid, void: empty }, i) => {
    const area = (mesh: typeof solid, alpha: number): readonly MarkArea[] => {
      const color: Rgba = [...colour(sizes, i), alpha];
      return mesh.triangles.length > 0 ? [{ ...mesh, color, behind: 'faint' }] : [];
    };
    return [...area(solid, SOLID), ...area(empty, VOID)];
  });
}

/** Table of the element sizes, which is also the legend of the section, with the controls of the section. */
export function Elements({ sizes, cut }: { readonly sizes: Sizes; readonly cut: boolean }) {
  const { app } = useUiContext();
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const section = useAppState((state) => state.elementSection);
  const choose = (next: ElementSection | null) => app.actions.setElementSection(next);
  const total = sizes.reduce((sum, { count }) => sum + count, 0);
  const share = new Intl.NumberFormat(locale, { style: 'percent' });
  return (
    <div className="opt-elements">
      <table>
        <caption>{t('opt.elementSizes')}</caption>
        <tbody>
          {sizes.map(({ size, count }, i) => {
            const [r, g, b] = colour(sizes, i);
            return (
              <tr key={size}>
                <th scope="row">
                  <i style={{ backgroundColor: `rgb(${r * 100}% ${g * 100}% ${b * 100}%)` }} />
                  {t('opt.value', { value: fieldNumber(locale, size), unit: t('unit.mm') })}
                </th>
                <td>{formatNumber(locale, count)}</td>
                <td>{share.format(count / total)}</td>
              </tr>
            );
          })}
        </tbody>
      </table>
      {cut && (
        <ChoiceField
          label="opt.section"
          value={section?.side ?? 'none'}
          options={SIDES}
          change={(side) => choose(side === 'none' ? null : { side, position: section?.position ?? MIDDLE })}
        />
      )}
      {cut && section && (
        <label className="opt-setting" title={t('opt.sectionHelp')}>
          <span>
            {t('opt.sectionPosition')}
            <output>{share.format(section.position)}</output>
          </span>
          <input
            type="range"
            min={0}
            max={1}
            step={SECTION_STEP}
            value={section.position}
            aria-label={t('opt.sectionPosition')}
            onChange={(e) => choose({ ...section, position: e.target.valueAsNumber })}
          />
        </label>
      )}
    </div>
  );
}
