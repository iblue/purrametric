// One request to the kernel of the earlier application, the WebAssembly module the application ships, from the command
// line: `locate` writes the located file of a part file, `measure` prints what that kernel builds of it.
//
//   node earlier.mjs <kernel.wasm> locate <in.fwpart> <out.fwpart>
//   node earlier.mjs <kernel.wasm> measure <in.fwpart>
//
// `measure` prints one line of JSON: `ok`, the `seconds` of the regeneration, the `errors` of its features
// (`<id>:<code>`), the `volume`, `area` and centroid `com` of the solid (null where there is none) and per sheet its
// `key`, the number of its `faces` and the area of its display mesh, `meshArea`, which lies below the area of the
// sheet by what the chords of the mesh cut off. The solid of an assembly holds the bodies of every component at its
// placement, and its integrals are the sums over all their faces: its volume is the sum of the volumes of the
// components, however their bodies overlap.
//
// The module is spoken to as the page speaks to it: a request is written into memory the module allocates
// (`fw_alloc`), `fw_request` answers the length of the reply at `fw_reply`: a header length (u32, little endian), the
// header as JSON (`ok`, `result` or `error`), padding to a multiple of 8 bytes, then the buffers the header refers to.
//
// Exit codes: 0 done; 2 wrong usage; 3 the kernel refuses the file; 4 the kernel stopped; 5 the file is no JSON.
import { readFileSync, writeFileSync } from 'node:fs';

/** The number of coordinates of one triangle of a display mesh: three corners of three coordinates. */
const TRIANGLE_COORDINATES = 9;

const [wasmPath, command, input, output] = process.argv.slice(2);
if (!wasmPath || !input || !['locate', 'measure'].includes(command) || (command === 'locate' && !output)) {
  console.error('usage: node earlier.mjs <kernel.wasm> locate <in.fwpart> <out.fwpart> | measure <in.fwpart>');
  process.exit(2);
}
let part;
try {
  part = JSON.parse(readFileSync(input, 'utf8'));
} catch {
  console.error('the file is no JSON');
  process.exit(5);
}

let memory = null;
let panic = null;
const text = (pointer, length) => new TextDecoder().decode(new Uint8Array(memory.buffer, pointer, length));
const { instance } = await WebAssembly.instantiate(readFileSync(wasmPath), {
  env: {
    fw_now: () => performance.now(),
    fw_unix_ms: () => Date.now(),
    fw_panic: (pointer, length) => {
      panic = text(pointer, length);
    },
  },
});
const kernel = instance.exports;
memory = kernel.memory;
let requests = 0;

/** Sends `message` and returns the header of the reply and where its buffers begin in the memory of the module. */
function request(message) {
  requests += 1;
  const bytes = new TextEncoder().encode(JSON.stringify({ id: requests, msg: message }));
  const pointer = kernel.fw_alloc(bytes.length);
  new Uint8Array(memory.buffer, pointer, bytes.length).set(bytes);
  kernel.fw_request(pointer, bytes.length);
  const reply = kernel.fw_reply();
  const headerLength = new DataView(memory.buffer, reply, 4).getUint32(0, true);
  const header = JSON.parse(text(reply + 4, headerLength));
  return { header, buffers: reply + ((4 + headerLength + 7) & ~7) };
}

/** The area of the display mesh `reference` names among the buffers at `buffers`: three corners per triangle. */
function meshArea(reference, buffers) {
  if (!reference || reference.type !== 'f32') {
    return null;
  }
  const start = buffers + reference.offset;
  const p = new Float32Array(memory.buffer.slice(start, start + reference.len * 4));
  let area = 0;
  for (let i = 0; i + TRIANGLE_COORDINATES <= p.length; i += TRIANGLE_COORDINATES) {
    const [ux, uy, uz] = [p[i + 3] - p[i], p[i + 4] - p[i + 1], p[i + 5] - p[i + 2]];
    const [vx, vy, vz] = [p[i + 6] - p[i], p[i + 7] - p[i + 1], p[i + 8] - p[i + 2]];
    area += 0.5 * Math.hypot(uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx);
  }
  return area;
}

function locate() {
  const { header } = request({ type: 'locate', part });
  if (header.ok !== true) {
    console.error(`refused: ${header.error}`);
    process.exit(3);
  }
  writeFileSync(output, JSON.stringify(header.result));
}

function measure() {
  const started = performance.now();
  const regenerated = request({ type: 'regen', part, fresh: true, tag: 'measured' });
  const out = { ok: regenerated.header.ok === true, seconds: Number(((performance.now() - started) / 1000).toFixed(2)) };
  if (!out.ok) {
    out.error = regenerated.header.error;
    console.log(JSON.stringify(out));
    process.exit(3);
  }
  const result = regenerated.header.result;
  out.errors = (result.errors ?? []).map(([feature, error]) => `${feature}:${error?.code}`);
  out.sheets = (result.surfaces ?? []).map(([key, sheet]) => ({
    key,
    faces: sheet?.faces?.length ?? null,
    meshArea: meshArea(sheet?.mesh?.positions, regenerated.buffers),
  }));
  const mass = request({ type: 'massProps', tag: 'measured' });
  const solid = mass.header.ok === true ? mass.header.result : null;
  out.volume = solid?.volume ?? null;
  out.area = solid?.area ?? null;
  out.com = solid?.com ?? null;
  console.log(JSON.stringify(out));
}

try {
  if (command === 'locate') {
    locate();
  } else {
    measure();
  }
} catch (error) {
  console.error(`the kernel stopped: ${panic ?? String(error)}`);
  process.exit(4);
}
