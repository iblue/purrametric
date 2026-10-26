// The kernel client: the queue of requests to the kernel and the transports that carry them (the kernel as WebAssembly
// in a web worker, or the native kernel over HTTP), and the client of a debugger of the native kernel.
export type { DebugProtocol } from '@vscode/debugprotocol';

export { AUTOSAVE_KEY, type AutosaveStorage, type KeyValueStorage, keyValueAutosave } from './autosave';
export { createKernelWorker } from './create-worker';
export {
  type BytesText,
  bytesTextIn,
  DAP_EVENT,
  type Declaration,
  DECLARATION_COMMAND,
  declarationIn,
  isEvent,
  isProtocolMessage,
  isRecord,
  isRequest,
  isResponse,
  SESSION_REQUEST,
  type SessionBody,
  type SourceBreakpoints,
  SOURCE_PARAMETER,
  SOURCE_PATH,
  TEXT_COMMAND,
} from './debug/bridge-protocol';
export { type DapChannel, DapClient, type DapCommand, DapError, type DapRequests } from './debug/dap-client';
export { type Fetch, HttpTransport, KERNEL_ENDPOINT, SESSION_HEADER } from './http-transport';
export {
  AUTOSAVE_TAG,
  type BusyState,
  type ClientEvent,
  type ClientListener,
  KernelClient,
  type RequestOptions,
  type RequestOutcome,
  type SessionLossCause,
} from './kernel-client';
export { LOG_LIMIT, type RequestLogEntry, type RequestPurpose, type RequestStatus } from './request-log';
export {
  type CancellableTransport,
  isCancellable,
  type Transport,
  TransportError,
  type TransportFailure,
} from './transport';
export { type CreateWorker, type WorkerPort, WorkerTransport } from './worker-transport';
