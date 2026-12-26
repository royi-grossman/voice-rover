/** Which way the held keys or buttons point: forward and left, -1 to 1 each. */
export function wish(held: ReadonlySet<string>): { linear: number; angular: number } {
  const any = (...names: string[]) => (names.some((n) => held.has(n)) ? 1 : 0);
  return {
    linear: 0.4 * any('w', 'forward') - 0.15 * any('s', 'back'),
    angular: any('a', 'left') - any('d', 'right'),
  };
}
