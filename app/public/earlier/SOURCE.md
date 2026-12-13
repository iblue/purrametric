# The kernel of the earlier application

`kernel.wasm` is the kernel of the earlier application as a WebAssembly module. The page loads it when a file of that application is opened, to locate the file: it regenerates the part once and adds where its references resolve to, in space.

- Commit of the earlier repository: `f23d334760bf291c11f75775e81636b6dce00baa`
- Built in its directory `kernel/` with: `cargo build --profile web --target wasm32-unknown-unknown -p fw-wasm`
- Size: 10027871 bytes

Written by `app/scripts/build-earlier-kernel.mjs`, which builds the module again from a checkout of the earlier repository.
