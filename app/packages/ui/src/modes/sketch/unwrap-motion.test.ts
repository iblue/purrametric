import type { Revived, UnwrapStageView } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { EnvironmentDouble } from '../../components/shell.fixture';
import { createUiStore, type Unwrapped } from '../../ui-store';
import { eased, SHADOW_FADE_MS, UNWRAP_MOVE_MS, unwrapMotion } from './unwrap-motion';

/** Where the camera looked from before Unwrap. */
const CAMERA = { orientation: [0, 0, 0, 1], target: [1, 2, 3], height: 7 } as const;

/** The stage `stage` as a kernel without Faces gives it. */
function stageOf(stage: number): Revived<UnwrapStageView> {
  return { stage, turns: [], faces: [] };
}

/**
 * The timing of Unwrap and Wrap with a kernel that answers each stage once `answer` is called, in the order asked, and
 * gives none where `refuses` says so.
 */
function timed(refuses: (stage: number) => boolean = () => false) {
  const ui = createUiStore('en');
  const environment = new EnvironmentDouble();
  const asked: number[] = [];
  const waiting: (() => void)[] = [];
  const motion = unwrapMotion({
    ui,
    environment,
    stageAt: (stage) =>
      new Promise((resolve) => {
        asked.push(stage);
        waiting.push(() => resolve(refuses(stage) ? null : stageOf(stage)));
      }),
  });
  /** Answers the questions on their way and lets the promises settle. */
  const answer = async () => {
    for (const settle of waiting.splice(0)) {
      settle();
    }
    await Promise.resolve();
    await Promise.resolve();
  };
  const shown = () => ui.getState().unwrapped?.shown ?? null;
  const start = (unwrapped: Unwrapped['shown']) =>
    ui.setState({ unwrapped: { camera: CAMERA, shown: unwrapped, strain: null } });
  return { ui, environment, asked, answer, shown, start, motion };
}

describe('eased', () => {
  it('sets out and arrives at rest, exactly at the ends, and is halfway at half the time', () => {
    expect(eased(0)).toBe(0);
    expect(eased(1)).toBe(1);
    expect(eased(0.5)).toBe(0.5);
    // Symmetric, and slow at both ends.
    for (const t of [0.1, 0.3, 0.45]) {
      expect(eased(t) + eased(1 - t)).toBeCloseTo(1, 12);
    }
    expect(eased(0.01)).toBeLessThan(0.01);
    expect(eased(0.99)).toBeGreaterThan(0.99);
  });
});

describe('unwrapMotion', () => {
  it('moves the Faces to the flat stage by stage, asking one at a time, then fades the shadows in', async () => {
    const { environment, asked, answer, shown, start } = timed();
    start({ kind: 'moving', toward: 'flat', stage: null });
    environment.frame(0);
    expect(asked).toEqual([0]);
    // While the answer is on its way the frames ask nothing more.
    environment.frame(UNWRAP_MOVE_MS / 4);
    expect(asked).toEqual([0]);
    await answer();
    expect(shown()).toEqual({ kind: 'moving', toward: 'flat', stage: stageOf(0) });
    environment.frame(UNWRAP_MOVE_MS / 4);
    expect(asked).toEqual([0, 0.5]);
    await answer();
    expect(shown()).toEqual({ kind: 'moving', toward: 'flat', stage: stageOf(0.5) });
    // Past the time, the last stage: the Faces arrive in the flat, the shadows not yet shown.
    environment.frame(UNWRAP_MOVE_MS);
    expect(asked).toEqual([0, 0.5, 1]);
    await answer();
    expect(shown()).toEqual({ kind: 'flat', shadows: 0, fading: 'in' });
    environment.frame(0);
    environment.frame(SHADOW_FADE_MS / 4);
    expect(shown()).toEqual({ kind: 'flat', shadows: 0.25, fading: 'in' });
    environment.frame(SHADOW_FADE_MS);
    expect(shown()).toEqual({ kind: 'flat', shadows: 1, fading: null });
    // At rest nothing more is timed.
    environment.frame(SHADOW_FADE_MS);
    expect(shown()).toEqual({ kind: 'flat', shadows: 1, fading: null });
    expect(asked).toEqual([0, 0.5, 1]);
  });

  it('fades the shadows out, then moves the Faces back and ends at rest on them, keeping the camera meanwhile', async () => {
    const { ui, environment, asked, answer, shown, start } = timed();
    start({ kind: 'flat', shadows: 1, fading: 'out' });
    environment.frame(0);
    environment.frame(SHADOW_FADE_MS / 2);
    expect(shown()).toEqual({ kind: 'flat', shadows: 0.5, fading: 'out' });
    environment.frame(SHADOW_FADE_MS / 2);
    expect(shown()).toEqual({ kind: 'moving', toward: 'faces', stage: null });
    expect(ui.getState().unwrapped?.camera).toEqual(CAMERA);
    environment.frame(0);
    expect(asked).toEqual([1]);
    await answer();
    environment.frame(UNWRAP_MOVE_MS / 2);
    expect(asked).toEqual([1, 0.5]);
    await answer();
    expect(shown()).toEqual({ kind: 'moving', toward: 'faces', stage: stageOf(0.5) });
    environment.frame(UNWRAP_MOVE_MS / 2);
    expect(asked).toEqual([1, 0.5, 0]);
    await answer();
    expect(ui.getState().unwrapped).toBeNull();
  });

  it('under reduced motion ends every phase in its first frame, where full motion ends it after its time', async () => {
    const { ui, environment, asked, answer, shown, start } = timed();
    ui.setState({ motion: 'reduced' });
    // Unwrap: the last stage is asked at once, and the shadows are in at the frame after the Faces arrived.
    start({ kind: 'moving', toward: 'flat', stage: null });
    environment.frame(0);
    expect(asked).toEqual([1]);
    await answer();
    expect(shown()).toEqual({ kind: 'flat', shadows: 0, fading: 'in' });
    environment.frame(0);
    expect(shown()).toEqual({ kind: 'flat', shadows: 1, fading: null });
    // Wrap: the shadows are out at once, and the first stage of the way back is the last one.
    start({ kind: 'flat', shadows: 1, fading: 'out' });
    environment.frame(0);
    expect(shown()).toEqual({ kind: 'moving', toward: 'faces', stage: null });
    environment.frame(0);
    expect(asked).toEqual([1, 0]);
    await answer();
    expect(ui.getState().unwrapped).toBeNull();
  });

  it('arrives at once where the kernel gives no stage', async () => {
    const { environment, answer, shown, start } = timed(() => true);
    start({ kind: 'moving', toward: 'flat', stage: null });
    environment.frame(0);
    await answer();
    expect(shown()).toEqual({ kind: 'flat', shadows: 0, fading: 'in' });
  });

  it('drops a stage answered after the movement ended or turned', async () => {
    const { ui, environment, answer, shown, start } = timed();
    start({ kind: 'moving', toward: 'flat', stage: null });
    environment.frame(0);
    // The sketch closes, which ends the movement, before the kernel answers.
    ui.setState({ unwrapped: null });
    await answer();
    expect(shown()).toBeNull();
  });

  it('times nothing once disposed', async () => {
    const { environment, asked, answer, shown, start, motion } = timed();
    start({ kind: 'moving', toward: 'flat', stage: null });
    environment.frame(0);
    motion.dispose();
    await answer();
    environment.frame(UNWRAP_MOVE_MS);
    expect(asked).toEqual([0]);
    expect(shown()).toEqual({ kind: 'moving', toward: 'flat', stage: null });
  });
});
