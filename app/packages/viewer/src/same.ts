// Whether two values given to the viewer are the same: equal as data, part by part, so that a setter of the viewer
// takes what it is given as no change when it equals what it shows.

/**
 * Whether two values are equal as data: the same object, or the same primitive (by `===`, so that NaN equals nothing);
 * else lists, maps and plain objects with equal parts in the same places, typed arrays with the same bytes, and sets
 * with the same elements (by `===`). Objects of other kinds, or of two different kinds, are equal only as the same
 * object.
 *
 * # Preconditions
 * The values hold no cycle.
 *
 * # Cost
 * O(n) for the n parts it compares, which ends at the first that differs; the parts that are the same object on both
 * sides are not looked into, so that data that keeps what did not change (e.g. the meshes of the faces of a view) is
 * compared in the size of what is new.
 */
export function sameValue<T>(a: T, b: T): boolean {
  return equalParts(a, b);
}

/** See `sameValue`, for values of any type. */
function equalParts(a: unknown, b: unknown): boolean {
  if (a === b) {
    return true;
  }
  if (typeof a !== 'object' || typeof b !== 'object' || a === null || b === null) {
    return false;
  }
  if (Object.getPrototypeOf(a) !== Object.getPrototypeOf(b)) {
    return false;
  }
  if (Array.isArray(a) && Array.isArray(b)) {
    return a.length === b.length && a.every((part, i) => equalParts(part, b[i]));
  }
  if (ArrayBuffer.isView(a) && ArrayBuffer.isView(b)) {
    return sameElements(a, b);
  }
  if (a instanceof Map && b instanceof Map) {
    if (a.size !== b.size) {
      return false;
    }
    for (const [key, part] of a) {
      if (!b.has(key) || !equalParts(part, b.get(key))) {
        return false;
      }
    }
    return true;
  }
  if (a instanceof Set && b instanceof Set) {
    return a.size === b.size && [...a].every((element) => b.has(element));
  }
  if (!isPlainObject(a) || !isPlainObject(b)) {
    return false;
  }
  const keys = Object.keys(a);
  return (
    keys.length === Object.keys(b).length && keys.every((key) => Object.hasOwn(b, key) && equalParts(a[key], b[key]))
  );
}

/** Whether an object is a plain object (made by a literal or `Object.create(Object.prototype)`), a record of its keys. */
function isPlainObject(value: object): value is Record<string, unknown> {
  return Object.getPrototypeOf(value) === Object.prototype;
}

/** Whether two typed arrays of one kind hold the same bytes. */
function sameElements(a: ArrayBufferView, b: ArrayBufferView): boolean {
  if (a.byteLength !== b.byteLength) {
    return false;
  }
  const left = new Uint8Array(a.buffer, a.byteOffset, a.byteLength);
  const right = new Uint8Array(b.buffer, b.byteOffset, b.byteLength);
  for (let i = 0; i < left.length; i++) {
    if (left[i] !== right[i]) {
      return false;
    }
  }
  return true;
}
