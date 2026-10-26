// Keys for the rows of the debug tools that stay from one stop of the debugger (or one answer of the kernel) to the
// next, so that a row keeps its place and its state.

/**
 * Keys for rows by their names, which stay from one stop to the next: the name, and for a name that occurs again (a
 * shadowed variable, two scopes of registers) how often it occurred before.
 */
export function nameKeys(names: readonly string[]): string[] {
  const seen = new Map<string, number>();
  return names.map((name) => {
    const before = seen.get(name) ?? 0;
    seen.set(name, before + 1);
    return `${name}#${String(before)}`;
  });
}
