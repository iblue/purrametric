// @vitest-environment jsdom
import { describe, expect, it } from 'vitest';

import { availableViewer } from './viewer';

/** A canvas without WebGL 2 and without a 2D context, like one in a browser that runs neither. */
function canvasWithoutContexts(): HTMLCanvasElement {
  const element = document.createElement('canvas');
  element.getContext = () => null;
  return element;
}

describe('availableViewer', () => {
  it('gives no viewer where the browser has no WebGL 2, instead of throwing', () => {
    const canvases = { model: canvasWithoutContexts(), overlay: canvasWithoutContexts() };
    expect(availableViewer(canvases, { motion: 'full', rendering: 'full', theme: 'light' })).toBeNull();
  });

  it('lets any other error of the viewer through, as a bug', () => {
    const broken = document.createElement('canvas');
    broken.getContext = () => {
      throw new TypeError('broken canvas');
    };
    expect(() =>
      availableViewer({ model: broken, overlay: broken }, { motion: 'full', rendering: 'full', theme: 'light' }),
    ).toThrow('broken canvas');
  });
});
