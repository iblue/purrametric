// The channel to the native kernel inside the desktop app: every exchange calls a command of the app's process with the
// JSON of the request as raw body and the session's id and the number of the exchange as headers, as over HTTP; the
// command resolves with the envelope as raw bytes. A stop calls a second command with the session and the number.
import { EXCHANGE_HEADER, SESSION_HEADER } from './http-transport';
import { abortable, type SessionChannel } from './session-transport';
import { TransportError } from './transport';

/** The command of the desktop app that handles one exchange. */
export const EXCHANGE_COMMAND = 'kernel_exchange';

/** The command of the desktop app that stops the exchanges of a session up to a number. */
export const STOP_COMMAND = 'kernel_stop';

/**
 * Calls a command of the desktop app's process, as the webview's IPC does (the `invoke` of the shell's API): with a
 * raw body and headers, or with arguments as JSON. Resolves with what the command returns (an `ArrayBuffer` for raw
 * bytes) and rejects with the error it returns.
 */
export type Invoke = (
  command: string,
  args: Uint8Array<ArrayBuffer> | Record<string, unknown>,
  options?: { readonly headers: Record<string, string> },
) => Promise<unknown>;

/**
 * The channel over the IPC of the desktop app's webview.
 *
 * # Preconditions
 * Runs in the desktop app's webview: `invoke` reaches its process.
 */
export function ipcChannel(invoke: Invoke): SessionChannel {
  return {
    async send(session, exchange, request, signal) {
      let reply: unknown;
      try {
        reply = await abortable(
          invoke(EXCHANGE_COMMAND, request, {
            headers: { [SESSION_HEADER]: session, [EXCHANGE_HEADER]: String(exchange) },
          }),
          signal,
        );
      } catch (error) {
        throw error instanceof TransportError ? error : new TransportError('unreachable', String(error));
      }
      if (!(reply instanceof ArrayBuffer)) {
        throw new TransportError('unreachable', 'the reply of the kernel is no bytes');
      }
      return reply;
    },
    async stop(session, exchange, signal) {
      await abortable(invoke(STOP_COMMAND, { session, exchange }), signal);
    },
  };
}
