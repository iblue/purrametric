// Display of the design space. A solved optimization produces an additional solid inside
// the source. Its inputs yield to it while it is present, unless explicitly shown.

import type { NameId, OptimizationSpec, PartView, Revived } from '@purrametric/protocol';

/** The source and masking Bodies of a study, once each, including while its source awaits a pick. */
export function studyInputs(study: Revived<OptimizationSpec>): ReadonlySet<NameId> {
  const bodies = new Set<NameId>();
  if (study.source !== null) bodies.add(study.source);
  for (const region of study.regions) {
    if (region.type === 'bodies') {
      for (const body of region.bodies) bodies.add(body);
    }
  }
  return bodies;
}

/** All inputs with a live result. Suppression and rollback end an input's automatic hiding. */
function covered(part: Revived<PartView> | null): Set<NameId> {
  const inputs = new Set<NameId>();
  for (const feature of part?.features ?? []) {
    if (feature.spec.type === 'optimizeTopology' && feature.optimization) {
      for (const body of studyInputs(feature.spec.study)) inputs.add(body);
    }
  }
  return inputs;
}

/**
 * Tracks the contributions to the store's hidden Bodies. Explicit show or hide always wins
 * until the current result goes away. A hidden Body that predates a result stays hidden on undo.
 */
export class StudyVisibility {
  private inputs = new Set<NameId>();
  private automatic = new Set<NameId>();

  /** Replaces all Body preferences on a document change. */
  reset(part: Revived<PartView> | null): ReadonlySet<NameId> {
    this.inputs = covered(part);
    this.automatic = new Set(this.inputs);
    return new Set(this.automatic);
  }

  /** Yields control of the specified Bodies to an explicit show or hide action. */
  manual(bodies: readonly NameId[]): void {
    for (const name of bodies) this.automatic.delete(name);
  }

  /** Updates only the changes of input membership. The returned set is safe to keep in a snapshot. */
  changed(part: Revived<PartView>, hidden: ReadonlySet<NameId>): ReadonlySet<NameId> {
    const next = covered(part);
    if (next.size === 0 && this.inputs.size === 0) return hidden;
    const updated = new Set(hidden);
    for (const name of this.automatic) {
      if (!next.has(name)) {
        this.automatic.delete(name);
        updated.delete(name);
      }
    }
    for (const name of next) {
      if (!this.inputs.has(name) && !updated.has(name)) {
        this.automatic.add(name);
        updated.add(name);
      }
    }
    this.inputs = next;
    return updated;
  }
}
