// A smooth transition of the camera from one pose to another, as a function of time, so that a change of view keeps
// the user oriented.
import { lerp } from '../math/vec3';
import { slerp } from '../math/quat';
import { check } from '../bug';
import type { CameraPose } from './camera';

/** How long a transition of the view takes, in milliseconds: long enough to follow, short enough not to wait for. */
export const TRANSITION_MILLISECONDS = 350;

/** Ease in and out (quadratic): slow at both ends, so that the view neither jerks off nor stops abruptly. */
function ease(t: number): number {
  return t < 1 / 2 ? 2 * t * t : 1 - (-2 * t + 2) ** 2 / 2;
}

/**
 * A transition between two poses. Invariant: `duration` is positive. The orientation turns on the shortest arc, target
 * and height move linearly, all on the same eased time.
 */
export class CameraAnimation {
  /**
   * Creates the transition from `from` to `to`, starting at `start` (milliseconds of the caller's clock) and lasting
   * `duration` milliseconds.
   *
   * # Preconditions
   * `duration` is positive.
   *
   * # Errors
   * Throws `ViewerBug` for a duration that is not positive.
   */
  constructor(
    private readonly from: CameraPose,
    private readonly to: CameraPose,
    private readonly start: number,
    private readonly duration: number = TRANSITION_MILLISECONDS,
  ) {
    check(duration > 0, `the duration of a camera animation is positive, not ${duration}`);
  }

  /** The pose at time `now` (milliseconds, the clock of `start`): `from` before the start, `to` after the end. */
  poseAt(now: number): CameraPose {
    const t = ease(Math.min(1, Math.max(0, (now - this.start) / this.duration)));
    return {
      orientation: slerp(this.from.orientation, this.to.orientation, t),
      target: lerp(this.from.target, this.to.target, t),
      height: this.from.height + (this.to.height - this.from.height) * t,
    };
  }

  /** Whether the transition has reached its end at time `now`. */
  isDone(now: number): boolean {
    return now >= this.start + this.duration;
  }
}
