# Restarting the kernel

## Goal

A kernel that dies on a request costs the user at most what that request would have done. Afterwards the application works: the part is open as it was last applied, the open page of the feature is back with its values, and a message says what happened. The application never restarts the kernel in a loop, whatever the cause.

## Principle

**A request that ended a session is never sent again on its own, and the number of sessions that end without an action of the user is bounded.**

After a restart the application brings back what was open, and what is open asks the kernel for the same things as before: the page of a feature asks for its input and its preview, an evaluation for its values, the views for finer meshes. A request that killed the kernel would therefore come back by itself. The kernel is deterministic, so it would kill the next session too.

The client of the kernel holds the rule, since every request passes through it. It cannot compare requests across sessions, because every session numbers the names anew. It therefore withholds by the *kind* of request, until the user acts.

What counts as an action is what the frame of the UI hears on the window: a press of the pointer, a click, a key, a turn of the wheel, an input, a drop. The bare motion of the pointer is none, so a request that follows the pointer kills one session, not one per frame.

## Cases

| The session ended on | What is not repeated | What the user has afterwards |
|---|---|---|
| The preview of a page, or applying the page | The preview, until the user acts and changes the draft, also after a reload of the browser's page | The part, the page with its values, a message on the page |
| Another request of the application (an evaluation, the input of a feature, a sketch, a cage) | Requests of its kind, until the user acts | The part and what was open; what the request computes is missing |
| `resync`, `openSketch`, `openSubd`, which bring back what was open | As above | The part, in the model |
| Finer meshes (`refresh`) | As above, and the part is opened with the kernel's default meshes | The part, coarser until the user changes the view |
| Opening the kept part with the meshes the views ask for | Opening it that way, until its content changes | The part, coarser |
| Opening the kept part with the default meshes, or the kernel refuses its content | Opening it, until its content changes | An empty part and a message; the content stays kept until the empty part changes |
| A font | Giving that font to any session | The part, without the font |
| Writing the part for the autosave | Nothing sends it again before the next change | The part as last saved |
| The handshake of a restart, or an empty part | Everything: the client gives up | The message that the kernel cannot be reached, with a button to try again |
| A request the user cancelled, where that ends the session (the worker) | Requests of its kind, and the preview of the page, until the user acts | The part and the page with its values |

After two sessions ended without an action of the user, the client sends only `resync`, `openSketch` and `openSubd`, each until a session ends on it. This bounds the restarts for causes the table does not know. The restore itself is bounded as well: each attempt that fails takes away one of the ways to open the part, or one font.

## The native kernel

The native kernel answers a request that panicked outside a feature with the HTTP status 500 and no longer knows the session. A process that died answers nothing. In both cases the client reports the kernel unreachable. That the session is gone it learns from the next request: from one that waited behind the request without a reply, and then it opens the part again at once, or, where none waited, when the user asks to connect again. Either way it treats the request that got no reply as the one that ended the session, unless the session turns out to live, so the way back on its own is bounded as every restart is. Opening the kept part counts as deadly only when it got no reply twice in a row, because a single missing reply can be the network.

## A reload of the browser's page

The page keeps what is open for the time after a reload. If the session ended on the preview of the open draft, this is kept with it, also while a restart is still running, and the new page does not ask for the preview. If the page is reloaded while the deadly preview runs for the first time, the new page asks once, and the rule then holds there. The kept part is opened once per load of the page.
