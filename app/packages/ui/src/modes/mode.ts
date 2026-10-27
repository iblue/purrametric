// What every mode's page of the feature settings gets from the frame: the commands that end the mode, the same that
// the confirm buttons in the corner of the 3D view show.

/** The commands that end a mode: OK applies what the mode edits, Cancel drops it. */
export interface ModeConfirmation {
  readonly ok: string;
  readonly cancel: string;
}

/** Properties of the page of a mode. */
export interface ModePageProps {
  /** The commands that end the mode, or none where nothing ends it (the model). */
  readonly confirmation: ModeConfirmation | null;
}
