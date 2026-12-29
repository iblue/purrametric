// The kernel client: the queue of requests to the kernel and the transports that carry them (the kernel as WebAssembly
// in a web worker, or the native kernel over HTTP or over the IPC of the desktop app), the client of a debugger of the
// native kernel, and the client of the debug endpoints of the development server.
export type { DebugProtocol } from '@vscode/debugprotocol';

export {
  AUTOSAVE_KEY,
  type AutosaveStorage,
  type KeptPart,
  type KeyValueStorage,
  keyValueAutosave,
  type SafeStorage,
  safeStorage,
} from './autosave';
export { createKernelWorker } from './create-worker';
export { createEarlierWorker } from './earlier/create-earlier-worker';
export {
  type CreateEarlierWorker,
  EARLIER_WASM_PATH,
  type EarlierFiles,
  EarlierKernel,
  type EarlierWorkerPort,
  type Located,
} from './earlier/earlier-kernel';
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
export { DebugServerClient, DebugServerError } from './debug/debug-server-client';
export {
  type ApproveRequest,
  BUG_REPORT_PATH,
  type BugReportRequest,
  type ReportedObject,
  PART_APPROVE_PATH,
  PART_FILE_PATH,
  PART_SAVE_PATH,
  PART_TEST_PARAMETER,
  PART_TESTS_PATH,
  type SaveRequest,
} from './debug/debug-server-protocol';
export {
  EXCHANGE_HEADER,
  type Fetch,
  httpChannel,
  KERNEL_ENDPOINT,
  RELEASE_ENDPOINT,
  SESSION_HEADER,
  STOP_ENDPOINT,
} from './http-transport';
export { type ExchangeTimes, observeExchanges } from './exchange-times';
export { EXCHANGE_COMMAND, type Invoke, ipcChannel, STOP_COMMAND } from './ipc-transport';
export {
  ASSEMBLY_FORMAT,
  AUTOSAVE_TAG,
  type BusyState,
  changedPart,
  changesDocument,
  type ClientEvent,
  type ClientListener,
  type DocumentKind,
  documentKind,
  EARLIER_FORMAT,
  isUnlocated,
  type FontFile,
  KernelClient,
  type RequestOptions,
  type RequestOutcome,
  type RequestRole,
  REQUEST_ROLES,
  replacedDocument,
  type SessionLossCause,
} from './kernel-client';
export { type NewSessionId, randomSessionId, type SessionChannel, SessionTransport } from './session-transport';
export { LOG_LIMIT, type RequestLogEntry, type RequestPurpose, type RequestStatus } from './request-log';
export {
  type CancellableTransport,
  isCancellable,
  type Transport,
  TransportError,
  type TransportFailure,
} from './transport';
export { type CreateWorker, type WorkerPort, WorkerTransport } from './worker-transport';
