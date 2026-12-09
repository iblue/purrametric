// What the viewer shows of a SubD cage, independent of the GPU: the cage, its surface and how they are displayed, and
// the box around them for the camera.
import type { CageChanges, CageData, CageDisplay, SubdSurfaceMesh } from '../api';
import { check } from '../bug';
import type { Bounds } from '../math/bounds';
import { BoundsBuilder } from '../math/bounds';
import type { CageDelta } from './cage-model';
import { CageModel, touchesNothing } from './cage-model';
import { SubdSurface } from './subd-surface';
import { sameValue } from '../same';

/**
 * The cage and its surface. Invariant: `model` is the cage last set with the changes applied since, or none; the
 * surface holds the pieces last given. A cage or meshes equal to those last given (see `sameValue`) change nothing.
 */
export class CageScene {
  /** What is shown of the cage and the surface. */
  display: CageDisplay = 'both';
  /** The pieces of the surface. */
  readonly surface = new SubdSurface();
  private current: CageModel | null = null;
  /**
   * The cage last set, or none; `undefined` once a change touched it since, so that no cage counts as the same.
   */
  private given: CageData | null | undefined = null;
  /**
   * The meshes the surface was last replaced with as a whole, or none; `undefined` once the surface was updated piece
   * by piece since, so that no list counts as the same.
   */
  private surfaceGiven: readonly SubdSurfaceMesh[] | null | undefined = null;

  /** The cage, or none. */
  get model(): CageModel | null {
    return this.current;
  }

  /**
   * Takes a cage, replacing the one before, or none to remove it. Returns whether it is another cage than the one last
   * set: a cage equal to it, or none again, with no change that touched it since, change nothing.
   *
   * # Cost
   * O(n) for the n numbers of the cage when one is set, to compare it and to build its model.
   *
   * # Errors
   * Throws `ViewerBug` for an inconsistent cage; the cage before stays.
   */
  setCage(cage: CageData | null): boolean {
    if (this.given !== undefined && sameValue(cage, this.given)) {
      return false;
    }
    this.current = cage === null ? null : new CageModel(cage);
    this.given = cage;
    return true;
  }

  /**
   * Notes that the surface is replaced as a whole by `meshes` (none removes it), and returns whether they are others
   * than those it was last replaced with: meshes equal to them, or none again, with no update of a piece since, change
   * nothing.
   */
  replacesSurface(meshes: readonly SubdSurfaceMesh[] | null): boolean {
    if (this.surfaceGiven !== undefined && sameValue(meshes, this.surfaceGiven)) {
      return false;
    }
    this.surfaceGiven = meshes;
    return true;
  }

  /** Notes that the surface is updated piece by piece: whatever replaces it next is a change. */
  updatesSurface(): void {
    this.surfaceGiven = undefined;
  }

  /**
   * Applies changes to the cage; see `CageModel.applyChanges` for what they touch. After a change that touched it,
   * whatever cage is set next is a change.
   *
   * # Errors
   * Throws `ViewerBug` when there is no cage or the changes are invalid; nothing changes then.
   */
  updateCage(changes: CageChanges): { readonly model: CageModel; readonly delta: CageDelta } {
    check(this.current !== null, 'a change of a cage that is not set');
    const delta = this.current.applyChanges(changes);
    if (!touchesNothing(delta)) {
      this.given = undefined;
    }
    return { model: this.current, delta };
  }

  /** The box around the cage and the surface, or none if neither has a point. */
  get bounds(): Bounds | null {
    const builder = new BoundsBuilder();
    builder.addBounds(this.current?.bounds ?? null);
    builder.addBounds(this.surface.bounds);
    return builder.build();
  }
}
