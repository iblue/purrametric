// What a drag of the handle on the selection does to the cage: every amount it reaches is shown as a preview, the
// release makes the last one the edit, one step of the history, and the number of it stands at the handle, where the
// user can type another in its place. The operations are those the tool Transform builds, with the settings of the
// handle; no tool is chosen for it. It knows neither the pointer nor the handles.
import type { Revived, SubdOp } from '@purrametric/protocol';
import type { App, HeldSubd, SubdSelection } from '@purrametric/store';
import type { StoreApi } from 'zustand/vanilla';

import type { UiState } from '../../ui-store';
import { hideHandleValue, showHandleValue } from '../handle-value';
import type { Vec } from '../manipulator';
import { type HandleAmount, NEUTRAL_AMOUNT } from './handle-amounts';
import { type HandleSpace, valuesOfSettings } from './handle-settings';
import { type BuildContext, defaultValues, type SelectedElements, selectedElements, type Values } from './tool';
import { buildContextOf } from './tool-run';
import { TRANSFORM_TOOL } from './tools-shape';

/** How a drag begins: what stays the same for every amount of it. */
export interface MoveStart {
  /** The space the amounts are given in. */
  readonly space: HandleSpace;
  /** Whether the selected faces or boundary edges are extruded in place first, in the same step. */
  readonly extrude: boolean;
  /** What the selection is turned about and scaled from, in world coordinates. */
  readonly pivot: Vec;
}

/** The drags of the handle, one at a time, and the last one made. */
export interface HandleMoves {
  /**
   * Begins a drag on what is selected now; the last one made can be typed no more.
   *
   * # Preconditions
   * No drag is under way, and something is selected.
   */
  begin(start: MoveStart): void;
  /** Shows the cage with the amount the drag has reached; nothing without a drag. */
  reach(amount: HandleAmount): void;
  /** Ends the drag and makes the amount reached last a step of the history; an amount of nothing is none. */
  release(): void;
  /** Ends the drag and shows the cage as it was. */
  cancel(): void;
  /** Stops following the cage and takes the number at the handle away. */
  dispose(): void;
}

/** The operations of an amount, or none for an amount that moves nothing. */
type Build = (amount: HandleAmount, value: number) => readonly Revived<SubdOp>[] | null;

/** A drag under way. */
interface Dragging {
  readonly build: Build;
  /** The amount reached last, or none before the first. */
  amount: HandleAmount | null;
  /** Whether the kernel was asked to show an amount and not yet to show the cage without it. */
  shown: boolean;
}

/** The last drag made: what a number typed takes the place of. */
interface Made {
  readonly build: Build;
  readonly amount: HandleAmount;
  /** The cage of the history and the selection it left; once either is another, it is not the last change any more. */
  readonly kept: HeldSubd;
  readonly selection: SubdSelection;
}

/** Whether two points are the same, coordinate by coordinate. */
function samePlace(a: Vec | null, b: Vec | null): boolean {
  return a === b || (a !== null && b !== null && a[0] === b[0] && a[1] === b[1] && a[2] === b[2]);
}

/** The operations of a drag that began with `start` on the elements `selected`, for any amount of it. */
function builder(start: MoveStart, selected: SelectedElements, context: BuildContext, settings: Values): Build {
  const [pivotX, pivotY, pivotZ] = start.pivot;
  const fixed = { space: start.space, extrude: start.extrude, pivotX, pivotY, pivotZ, pivotSet: 1 };
  return (amount, value) =>
    TRANSFORM_TOOL.build(
      selected,
      { ...defaultValues(TRANSFORM_TOOL), ...settings, ...amount.valuesFor(value), ...fixed },
      context,
    );
}

/**
 * The drags of the handle on the open cage.
 *
 * # Parameters
 * - `standing`: where the handle stands now, in world coordinates, or none while it is not shown: the number stands there.
 *
 * # Preconditions
 * The mode is `subd`.
 */
export function createHandleMoves(app: App, ui: StoreApi<UiState>, standing: () => Vec | null): HandleMoves {
  let dragging: Dragging | null = null;
  let made: Made | null = null;
  /** Whether a number typed is on its way to the kernel: its answer changes the cage without ending what it is of. */
  let replacing = false;

  const open = () => app.store.getState().subd;

  /** Puts the number of an amount at the handle, to be typed if `apply` is given. */
  const show = (amount: HandleAmount, apply: ((value: number) => void) | null) => {
    const at = standing();
    if (at !== null) {
      const { label, unit, value, range } = amount;
      showHandleValue(ui, { label, unit, value, range, at, apply });
    }
  };

  const forget = () => {
    made = null;
    hideHandleValue(ui);
  };

  /** Keeps the drag that made the current step of the history, whose number can be typed from now on. */
  const keep = (build: Build, amount: HandleAmount) => {
    const cage = open();
    if (cage === null || standing() === null) {
      // Nothing is selected any more: the number has no place.
      forget();
      return;
    }
    made = { build, amount, kept: cage.kept, selection: cage.selection };
    show(amount, type);
  };

  /** Puts `value` in the place of the amount of the last drag, as the same step of the history. */
  function type(value: number): void {
    const last = made;
    if (last === null || replacing) {
      return;
    }
    const ops = last.build(last.amount, value);
    if (ops === null || ops.length === 0) {
      // No motion is left of the drag: the step goes.
      void app.actions.undoSubd();
      return;
    }
    replacing = true;
    void app.actions.replaceSubdEdit(ops).then((result) => {
      replacing = false;
      if (result.kind === 'ok') {
        keep(last.build, { ...last.amount, value });
      }
    });
  }

  const stop = app.store.subscribe(({ subd: cage }) => {
    if (made === null || replacing) {
      return;
    }
    const other = cage !== null && cage.tool !== null && cage.tool.id !== TRANSFORM_TOOL.id;
    if (cage === null || other || cage.kept !== made.kept || cage.selection !== made.selection) {
      forget();
    } else if (!samePlace(standing(), ui.getState().handleValue?.at ?? null)) {
      show(made.amount, type);
    }
  });

  /** Ends the drag under way without an edit. */
  const drop = () => {
    const ended = dragging;
    dragging = null;
    hideHandleValue(ui);
    if (ended?.shown === true) {
      void app.actions.endSubdPreview();
    }
  };

  return {
    begin(start) {
      forget();
      const cage = open();
      if (cage === null) {
        return;
      }
      const context = buildContextOf(app.store.getState(), cage);
      const settings = valuesOfSettings(ui.getState().handleSettings);
      const build = builder(start, selectedElements(cage.selection.values()), context, settings);
      dragging = { build, amount: null, shown: false };
      if (cage.tool !== null) {
        // What was typed on the page of the tool Transform gives way to the drag, as its preview does.
        app.actions.setSubdValues(NEUTRAL_AMOUNT);
      }
    },

    reach(amount) {
      if (dragging === null) {
        return;
      }
      const same = dragging.amount?.value === amount.value && dragging.amount.unit === amount.unit;
      dragging.amount = amount;
      const ops = dragging.build(amount, amount.value);
      if (ops !== null) {
        // A move in a plane can reach the same length in another direction.
        if (!same || amount.range === 'nonNegative') {
          dragging.shown = true;
          void app.actions.previewSubd(ops);
        }
      } else if (dragging.shown) {
        dragging.shown = false;
        void app.actions.endSubdPreview();
      }
      show(amount, null);
    },

    release() {
      const ended = dragging;
      const ops = ended === null || ended.amount === null ? null : ended.build(ended.amount, ended.amount.value);
      if (ended === null || ended.amount === null || ops === null) {
        drop();
        return;
      }
      dragging = null;
      const { build, amount } = ended;
      void app.actions.editSubd(ops).then((result) => {
        if (dragging !== null) {
          // Another drag began meanwhile: the number is that of it.
          return;
        }
        if (result.kind === 'ok') {
          keep(build, amount);
        } else {
          drop();
          if (open()?.previewing === true) {
            void app.actions.endSubdPreview();
          }
        }
      });
    },

    cancel: drop,

    dispose() {
      stop();
      dragging = null;
      forget();
    },
  };
}
