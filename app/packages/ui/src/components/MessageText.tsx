// The text of a message in the page: its words, with every object it names as a reference that emphasizes the object
// in the view while the pointer is over it, as an item of a list of objects does.
import type { NameId } from '@purrametric/protocol';
import { Fragment, useEffect, useRef } from 'react';

import { useAppState, useUiContext } from '../context';
import type { Message } from '../i18n/i18n';

/** Properties of the text of a message. */
export interface MessageTextProps {
  readonly message: Message;
}

/**
 * The text of a message. An object it names is a reference: while the pointer is over it the object is hovered, in the
 * input of the open page where there is one (an error names what a feature was given, which the result shown may no
 * longer hold). A reference shows as hovered also while its object is hovered elsewhere, e.g. in the 3D view.
 */
export function MessageText({ message }: MessageTextProps) {
  const { app } = useUiContext();
  const hover = useAppState((state) => state.hover);
  // The object whose reference is under the pointer. Its hover ends with the message, which can leave the page from
  // under the pointer (a toast that times out, an error the next preview takes away).
  const pointed = useRef<NameId | null>(null);
  useEffect(
    () => () => {
      if (pointed.current !== null) {
        app.actions.setHover(null);
      }
    },
    [app],
  );
  return (
    <span className="message-text">
      {message.map((part, index) =>
        // The pieces of a text have no identity but their position.
        part.kind === 'text' ? (
          // oxlint-disable-next-line react/no-array-index-key
          <Fragment key={index}>{part.text}</Fragment>
        ) : (
          <span
            // oxlint-disable-next-line react/no-array-index-key
            key={index}
            className={`object-ref${part.name === hover ? ' hover' : ''}`}
            onPointerEnter={() => {
              pointed.current = part.name;
              app.actions.setHover(part.name, true);
            }}
            onPointerLeave={() => {
              pointed.current = null;
              app.actions.setHover(null);
            }}
          >
            {part.text}
          </span>
        ),
      )}
    </span>
  );
}
