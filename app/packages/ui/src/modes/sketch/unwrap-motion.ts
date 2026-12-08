// Unwrap and Wrap over time: while the open Surface Sketch is not at rest (see `Unwrapped`), each frame of the page
// says what its phase shows then. Moving, the Faces are at a stage that eases from 0 to 1 (Unwrap) or back (Wrap) over
// `UNWRAP_MOVE_MS`, and the kernel is asked where the Faces lie at that stage, one question at a time: the view shows
// the stage it gave last, so a slow answer shows fewer stages, never old ones. Fading, the turns beside the main one
// come in or go out over `SHADOW_FADE_MS`. Unwrap moves, then fades in; Wrap fades out, then moves back and ends at
// rest on the Faces. Under reduced motion (see `UiState.motion`) every phase takes no time: its first frame is at its
// end. The kernel decides every place; this only chooses when to ask.
import type { Revived, UnwrapStageView } from '@purrametric/protocol';
import type { Motion } from '@purrametric/viewer/api';
import type { StoreApi } from 'zustand/vanilla';

import type { UiEnvironment } from '../../commands/command';
import type { UiState, Unwrapped } from '../../ui-store';

/** How long the Faces take to move between the model and the flat, in milliseconds: about half a second. */
export const UNWRAP_MOVE_MS = 500;

/** How long the turns beside the main one take to fade in after Unwrap or out before Wrap, in milliseconds. */
export const SHADOW_FADE_MS = 200;

/** How long a phase takes under each motion, in milliseconds: as above, or no time at all. */
const DURATIONS: Readonly<Record<Motion, { readonly move: number; readonly fade: number }>> = {
  full: { move: UNWRAP_MOVE_MS, fade: SHADOW_FADE_MS },
  reduced: { move: 0, fade: 0 },
};

/** The share of its time a phase of `duration` ms has gone after `elapsed` ms: 1 from its end on, also at once for none. */
function shareOf(elapsed: number, duration: number): number {
  return elapsed >= duration ? 1 : elapsed / duration;
}

/**
 * The share of the way a movement has gone at the share `t` of its time: smoothstep, 3t² − 2t³, so that it sets out
 * and arrives at rest, and 0 and 1 at the ends exactly.
 */
export function eased(t: number): number {
  return t * t * (3 - 2 * t);
}

/** What the timing of Unwrap and Wrap works with. */
export interface UnwrapMotionDependencies {
  readonly ui: StoreApi<UiState>;
  /** The frames that time it. */
  readonly environment: UiEnvironment;
  /** Asks the kernel where the Faces lie at a stage; none if it gave nothing. */
  readonly stageAt: (stage: number) => Promise<Revived<UnwrapStageView> | null>;
}

/** The phase of a sketch that is not at rest, as what tells two phases apart; none at rest. */
function phaseOf(unwrapped: Unwrapped | null): string | null {
  if (unwrapped === null) {
    return null;
  }
  const { shown } = unwrapped;
  if (shown.kind === 'moving') {
    return `moving:${shown.toward}`;
  }
  return shown.fading === null ? null : `fading:${shown.fading}`;
}

/**
 * Times Unwrap and Wrap (module comment) until disposed: it runs whenever the state of the UI leaves rest.
 *
 * # Cost
 * One frame callback and at most one question to the kernel at a time; nothing at rest.
 */
export function unwrapMotion({ ui, environment, stageAt }: UnwrapMotionDependencies): { dispose(): void } {
  /** The phase being timed, with the time of the frame it set out at. */
  let timed: { readonly phase: string; readonly since: number } | null = null;
  /** What cancels the frame asked for; none while none is. */
  let cancel: (() => void) | null = null;
  /** Whether a question for a stage is on its way. */
  let asking = false;
  let disposed = false;

  /** Puts what is shown into the state, keeping the camera to turn back to. */
  const show = (unwrapped: Unwrapped, shown: Unwrapped['shown']) => ui.setState({ unwrapped: { ...unwrapped, shown } });

  /** Asks for the stage `stage` of the movement toward `toward`, the last one of it if `last`. */
  const ask = (stage: number, toward: 'flat' | 'faces', last: boolean) => {
    asking = true;
    const phase = `moving:${toward}`;
    void stageAt(stage).then((given) => {
      asking = false;
      const unwrapped = ui.getState().unwrapped;
      if (disposed || unwrapped === null || phaseOf(unwrapped) !== phase) {
        return;
      }
      if (given !== null && !last) {
        show(unwrapped, { kind: 'moving', toward, stage: given });
        return;
      }
      // At the end, or where the kernel gives no stage, the Faces arrive.
      if (toward === 'flat') {
        show(unwrapped, { kind: 'flat', shadows: 0, fading: 'in' });
      } else {
        ui.setState({ unwrapped: null });
      }
    });
  };

  const frame = (time: number) => {
    cancel = null;
    const unwrapped = ui.getState().unwrapped;
    const phase = phaseOf(unwrapped);
    if (disposed || unwrapped === null || phase === null) {
      timed = null;
      return;
    }
    // The next frame is asked for first: what this one puts into the state then asks for none.
    cancel = environment.nextFrame(frame);
    if (timed?.phase !== phase) {
      timed = { phase, since: time };
    }
    const { shown } = unwrapped;
    const durations = DURATIONS[ui.getState().motion];
    if (shown.kind === 'moving') {
      const share = shareOf(time - timed.since, durations.move);
      if (!asking) {
        ask(shown.toward === 'flat' ? eased(share) : 1 - eased(share), shown.toward, share === 1);
      }
    } else {
      const share = shareOf(time - timed.since, durations.fade);
      if (share < 1) {
        show(unwrapped, { ...shown, shadows: shown.fading === 'in' ? share : 1 - share });
      } else if (shown.fading === 'in') {
        show(unwrapped, { kind: 'flat', shadows: 1, fading: null });
      } else {
        show(unwrapped, { kind: 'moving', toward: 'faces', stage: null });
      }
    }
  };

  /** Asks for a frame where a phase runs and none is asked for yet. */
  const follow = () => {
    if (!disposed && cancel === null && phaseOf(ui.getState().unwrapped) !== null) {
      cancel = environment.nextFrame(frame);
    }
  };
  const unsubscribe = ui.subscribe((state, previous) => {
    if (state.unwrapped !== previous.unwrapped) {
      follow();
    }
  });
  follow();
  return {
    dispose() {
      disposed = true;
      unsubscribe();
      cancel?.();
      cancel = null;
    },
  };
}
