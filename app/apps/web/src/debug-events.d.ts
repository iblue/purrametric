// The type of the debug bridge's event on Vite's WebSocket, for the page and the development server alike: every
// payload of `pm:dap` is a DAP message.
import type { DebugProtocol } from '@purrametric/kernel-client';

declare module 'vite/types/customEvent.d.ts' {
  interface CustomEventMap {
    'pm:dap': DebugProtocol.ProtocolMessage;
  }
}
