// The fields of a text on the page of the open sketch: of the text the text tool places next, or of the selected text.
import type { NameId } from '@purrametric/protocol';
import { type App, named, type Op } from '@purrametric/store';
import { useEffect, useRef, useState } from 'react';
import type { StoreApi } from 'zustand/vanilla';

import { fontOfFile } from '../../browser-fonts';
import { useCommandContext } from '../../components/use-commands';
import { useTranslate, useUi, useUiContext } from '../../context';
import { ChoiceField, MeasureField, TextField } from '../../features/fields';
import type { UiState } from '../../ui-store';
import { editInTurn } from './edit-in-turn';
import type { TextView } from './sketch-model';

/** The fonts to choose from, and a button that loads another one, which is chosen then. */
function FontField({ value, change }: { readonly value: string; readonly change: (font: string) => void }) {
  const t = useTranslate();
  const { app, state, environment } = useCommandContext();
  const known = state.fonts.map(({ name, label }) => ({ value: name, code: label }));
  // The font of a part that this application has not: shown by its name.
  const options = known.some((option) => option.value === value) ? known : [...known, { value, code: value }];
  const load = async () => {
    const opened = await environment.openFont();
    switch (opened.kind) {
      case 'read': {
        const font = fontOfFile(opened.name, opened.bytes);
        if (await app.actions.addFont(font)) {
          change(font.name);
        }
        return;
      }
      case 'unreadable':
        app.actions.notify('error', { kind: 'fileUnreadable' });
        return;
      case 'tooLarge':
        app.actions.notify('error', { kind: 'fontTooLarge' });
        return;
      case 'cancelled':
        return;
    }
  };
  return (
    <>
      <ChoiceField label="sketch.textFont" value={value} options={options} change={change} />
      <div className="pm-buttons">
        <button type="button" className="pm-btn" onClick={() => void load()}>
          {t('sketch.loadFont')}
        </button>
      </div>
    </>
  );
}

/** The font and the height of the text the text tool places. */
export function TextDraftFields() {
  const { ui } = useUiContext();
  const draft = useUi((state) => state.textDraft);
  return (
    <>
      <FontField value={draft.font} change={(font) => ui.setState({ textDraft: { ...draft, font } })} />
      <MeasureField
        label="sketch.textHeight"
        unit="length"
        value={draft.height}
        change={(height) => ui.setState({ textDraft: { ...draft, height } })}
      />
    </>
  );
}

/** The operation that gives a text a string and a font; a string without a character to see deletes the text. */
function textOp(name: NameId, text: string, font: string): Op {
  return text.trim() === ''
    ? { type: 'removeEntity', entity: named(name) }
    : { type: 'setText', entity: named(name), text, font };
}

/**
 * The characters as a message lists them: one that shows nothing by itself (a space, a mark of control) by its code.
 */
function shownCharacters(characters: string): string {
  return Array.from(characters, (character) =>
    /[\p{Z}\p{C}]/u.test(character)
      ? `U+${(character.codePointAt(0) ?? 0).toString(16).toUpperCase().padStart(4, '0')}`
      : character,
  ).join(' ');
}

/** What is typed into the string of a text: the string before and after, and the font of the text. */
interface Typing {
  readonly before: string;
  readonly typed: string;
  readonly font: string;
}

/** Applies what was typed into a text as one step of the history; a string typed back to what it was ends the preview. */
function applyTyped(app: App, ui: StoreApi<UiState>, name: NameId, taken: Typing | null): void {
  if (taken === null) {
    return;
  }
  if (taken.typed === taken.before) {
    void app.actions.endSketchPreview();
  } else {
    editInTurn(app, ui, [textOp(name, taken.typed, taken.font)]);
  }
}

/**
 * The string and the font of the selected text. The sketch shows the string as it is typed; leaving the field applies it
 * as one step of the history, Escape drops what was typed.
 *
 * # Preconditions
 * Used by one component per text, which is created anew for another one (by its `key`).
 */
export function SelectedTextFields({ text }: { readonly text: TextView }) {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  const edited = useUi((state) => state.editedText === text.name);
  const { text: string, font } = text.geometry;
  /** What is typed and not applied yet; none while nothing was typed. Shown, and kept for `take`. */
  const [typing, setTyping] = useState<Typing | null>(null);
  const pending = useRef<Typing | null>(null);
  const hold = (held: Typing | null) => {
    pending.current = held;
    setTyping(held);
  };
  /** What is typed, taken at once: who takes it applies or drops it, so that it is applied only once. */
  const take = (): Typing | null => {
    const taken = pending.current;
    hold(null);
    return taken;
  };

  const change = (typed: string) => {
    hold({ before: typing?.before ?? string, typed, font });
    void app.actions.previewSketch([{ type: 'setText', entity: named(text.name), text: typed, font }]);
  };
  const drop = () => {
    if (take() !== null) {
      void app.actions.endSketchPreview();
    }
    ui.setState({ editedText: null });
  };
  const finish = () => {
    applyTyped(app, ui, text.name, take());
    ui.setState({ editedText: null });
  };

  // The fields go with the selection, also while a string is typed: it is applied then as well, unless the sketch is gone.
  useEffect(
    () => () => {
      const taken = pending.current;
      pending.current = null;
      if (app.store.getState().sketch !== null) {
        applyTyped(app, ui, text.name, taken);
      }
    },
    [app, ui, text.name],
  );

  return (
    <>
      <TextField
        label="sketch.textString"
        value={typing?.typed ?? string}
        multiline
        focused={edited}
        change={change}
        leave={finish}
        cancel={drop}
      />
      <FontField
        value={font}
        change={(chosen) => editInTurn(app, ui, [textOp(text.name, take()?.typed ?? string, chosen)])}
      />
      {text.missingCharacters !== undefined && (
        <p className="pm-note" role="status">
          {t('sketch.textMissing', { characters: shownCharacters(text.missingCharacters) })}
        </p>
      )}
    </>
  );
}
