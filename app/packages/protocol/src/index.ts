// The messages between the UI and the kernel: the types and constants generated from the Rust crate pm-protocol,
// and the envelope.
export * from './generated';
export { BUFFER_ALIGNMENT, decodeEnvelope, EnvelopeError, type Revived } from './envelope';
