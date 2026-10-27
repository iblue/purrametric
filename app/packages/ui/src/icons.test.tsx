// @vitest-environment jsdom
import { cleanup, render } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { ICON_NAMES, Icon, type IconName } from './icons';

/** The svg element of an icon as the DOM has parsed it. */
function renderIcon(name: IconName): SVGSVGElement {
  const { container } = render(<Icon name={name} />);
  const svg = container.querySelector('svg');
  if (!(svg instanceof SVGSVGElement)) {
    throw new Error(`icon ${name} renders no svg`);
  }
  return svg;
}

/** The names of the icons whose svg element fails a check. */
function failing(check: (svg: SVGSVGElement) => boolean): IconName[] {
  return ICON_NAMES.filter((name) => {
    const passes = check(renderIcon(name));
    cleanup();
    return !passes;
  });
}

/** Whether every path of an icon starts with a move. */
function startsEveryPathWithMove(svg: SVGSVGElement): boolean {
  return [...svg.querySelectorAll('path')].every((path) => path.getAttribute('d')?.startsWith('M') === true);
}

describe('Icon', () => {
  afterEach(cleanup);

  it('draws every icon of the set', () => {
    expect(ICON_NAMES.length).toBeGreaterThan(0);
    expect(failing((svg) => svg.children.length > 0)).toEqual([]);
  });

  it('gives every icon well-formed SVG markup', () => {
    const parser = new DOMParser();
    const wellFormed = (svg: SVGSVGElement) =>
      parser.parseFromString(svg.outerHTML, 'image/svg+xml').querySelector('parsererror') === null;
    expect(failing(wellFormed)).toEqual([]);
  });

  it('starts every path with a move, without which a browser draws nothing of it', () => {
    expect(failing(startsEveryPathWithMove)).toEqual([]);
  });

  it('resolves every colour and width, so that no attribute is left empty or undefined', () => {
    expect(failing((svg) => !/undefined|=""/.test(svg.innerHTML))).toEqual([]);
  });
});
