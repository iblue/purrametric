// The messages between the UI and the kernel: the types and constants generated from the Rust crates pm-protocol and
// pm-server (the functions that draw values for the debugger), and the envelope.
export * from './generated';
export { encodeBase64 } from './base64';
export { BUFFER_ALIGNMENT, decodeEnvelope, encodeEnvelope, EnvelopeError, type Revived } from './envelope';
export {
  type ComposedView,
  composeView,
  EMPTY_VIEW,
  EMPTY_VIEWS,
  type MeshObjectKind,
  meshObjectKind,
  type ModelViews,
  sendsMeshOf,
  viewChanges,
  VIEW_KINDS,
} from './model-views';
