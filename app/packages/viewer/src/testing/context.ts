// A 2D context for the tests of the painters, for the tests of this package and of the packages above it.
// Only test files import this module (the lint rules forbid it elsewhere).

/**
 * A 2D context that answers with the given methods and properties and accepts every other call and every assignment
 * without effect: a method of the interface not in `methods` does nothing and returns `undefined`, and a property is
 * kept only where `methods` has it (a field or an accessor), so that a test can follow e.g. `globalAlpha`.
 */
export function silentContext(methods: object = {}): CanvasRenderingContext2D {
  const context = new Proxy(methods, {
    get: (object, key) => (key in object ? Reflect.get(object, key) : () => undefined),
    set: (object, key, value) => !(key in object) || Reflect.set(object, key, value),
  });
  // The proxy answers every other method of the interface with a function that does nothing.
  // oxlint-disable-next-line typescript/no-unsafe-type-assertion
  return context as unknown as CanvasRenderingContext2D;
}
