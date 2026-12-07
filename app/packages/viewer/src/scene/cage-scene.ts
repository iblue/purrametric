// What the viewer shows of a SubD cage, independent of the GPU: the cage, its surface and how they are displayed, and
// the box around them for the camera.
import type { CageChanges, CageData, CageDisplay } from '../api';
import { check } from '../bug';
import type { Bounds } from '../math/bounds';
import { BoundsBuilder } from '../math/bounds';
import type { CageDelta } from './cage-model';
import { CageModel } from './cage-model';
import { SubdSurface } from './subd-surface';

/**
 * The cage and its surface. Invariant: `model` is the cage last set with the changes applied since, or none; the
 * surface holds the pieces last given.
 */
export class CageScene {
  /** What is shown of the cage and the surface. */
  display: CageDisplay = 'both';
  /** The pieces of the surface. */
  readonly surface = new SubdSurface();
  private current: CageModel | null = null;

  /** The cage, or none. */
  get model(): CageModel | null {
    return this.current;
  }

  /**
   * Takes a cage, replacing the one before, or none to remove it.
   *
   * # Errors
   * Throws `ViewerBug` for an inconsistent cage; the cage before stays.
   */
  setCage(cage: CageData | null): CageModel | null {
    this.current = cage === null ? null : new CageModel(cage);
    return this.current;
  }

  /**
   * Applies changes to the cage.
   *
   * # Errors
   * Throws `ViewerBug` when there is no cage or the changes are invalid; nothing changes then.
   */
  updateCage(changes: CageChanges): { readonly model: CageModel; readonly delta: CageDelta } {
    check(this.current !== null, 'a change of a cage that is not set');
    return { model: this.current, delta: this.current.applyChanges(changes) };
  }

  /** The box around the cage and the surface, or none if neither has a point. */
  get bounds(): Bounds | null {
    const builder = new BoundsBuilder();
    builder.addBounds(this.current?.bounds ?? null);
    builder.addBounds(this.surface.bounds);
    return builder.build();
  }
}
