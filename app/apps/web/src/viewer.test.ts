// @vitest-environment jsdom
import { describe, expect, it } from 'vitest';

import { createWebViewer } from './viewer';

/** A canvas without WebGL 2 and without a 2D context, like one in a browser that runs neither. */
function canvasWithoutContexts(): HTMLCanvasElement {
  const element = document.createElement('canvas');
  element.getContext = () => null;
  return element;
}

describe('createWebViewer', () => {
  it('gives no viewer where the browser has no WebGL 2, instead of throwing', () => {
    const canvases = { model: canvasWithoutContexts(), overlay: canvasWithoutContexts() };
    expect(createWebViewer(canvases, { motion: 'full', rendering: 'full', theme: 'light' })).toBeNull();
  });
});
