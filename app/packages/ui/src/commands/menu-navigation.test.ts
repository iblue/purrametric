// Moving through a menu with the keys.
import { describe, expect, it } from 'vitest';

import { isMenuKey, type MenuShape, moveInMenu } from './menu-navigation';

/** Three columns: of four items (the second disabled), of two, and of three (the first and the last disabled). */
const SHAPE: MenuShape = [
  [true, false, true, true],
  [true, true],
  [false, true, false],
];

describe('moveInMenu', () => {
  it('goes down to the next enabled item and wraps from the last to the first', () => {
    expect(moveInMenu(SHAPE, { section: 0, item: 0 }, 'ArrowDown')).toEqual({ section: 0, item: 2 });
    expect(moveInMenu(SHAPE, { section: 0, item: 3 }, 'ArrowDown')).toEqual({ section: 1, item: 0 });
    expect(moveInMenu(SHAPE, { section: 2, item: 1 }, 'ArrowDown')).toEqual({ section: 0, item: 0 });
  });

  it('goes up to the previous enabled item and wraps from the first to the last', () => {
    expect(moveInMenu(SHAPE, { section: 0, item: 2 }, 'ArrowUp')).toEqual({ section: 0, item: 0 });
    expect(moveInMenu(SHAPE, { section: 1, item: 0 }, 'ArrowUp')).toEqual({ section: 0, item: 3 });
    expect(moveInMenu(SHAPE, { section: 0, item: 0 }, 'ArrowUp')).toEqual({ section: 2, item: 1 });
  });

  it('starts at the first item going down, and at the last going up, when none is in focus', () => {
    expect(moveInMenu(SHAPE, null, 'ArrowDown')).toEqual({ section: 0, item: 0 });
    expect(moveInMenu(SHAPE, null, 'ArrowUp')).toEqual({ section: 2, item: 1 });
  });

  it('goes to the first and the last enabled item by Home and End', () => {
    expect(moveInMenu(SHAPE, { section: 1, item: 1 }, 'Home')).toEqual({ section: 0, item: 0 });
    expect(moveInMenu(SHAPE, { section: 1, item: 1 }, 'End')).toEqual({ section: 2, item: 1 });
    expect(moveInMenu([[false, true], [true]], null, 'Home')).toEqual({ section: 0, item: 1 });
  });

  it('goes right and left to the enabled item of the next column nearest to the same row', () => {
    expect(moveInMenu(SHAPE, { section: 0, item: 3 }, 'ArrowRight')).toEqual({ section: 1, item: 1 });
    expect(moveInMenu(SHAPE, { section: 0, item: 0 }, 'ArrowRight')).toEqual({ section: 1, item: 0 });
    expect(moveInMenu(SHAPE, { section: 1, item: 1 }, 'ArrowRight')).toEqual({ section: 2, item: 1 });
    expect(moveInMenu(SHAPE, { section: 2, item: 1 }, 'ArrowLeft')).toEqual({ section: 1, item: 1 });
  });

  it('takes the upper of two equally near items to the left or right', () => {
    const shape: MenuShape = [
      [true, true, true],
      [true, false, true],
    ];
    expect(moveInMenu(shape, { section: 0, item: 1 }, 'ArrowRight')).toEqual({ section: 1, item: 0 });
  });

  it('skips a column without an enabled item, and stays where it is at the last column', () => {
    const shape: MenuShape = [[true], [false, false], [true, true]];
    expect(moveInMenu(shape, { section: 0, item: 0 }, 'ArrowRight')).toEqual({ section: 2, item: 0 });
    expect(moveInMenu(shape, { section: 2, item: 1 }, 'ArrowRight')).toEqual({ section: 2, item: 1 });
    expect(moveInMenu(shape, { section: 0, item: 0 }, 'ArrowLeft')).toEqual({ section: 0, item: 0 });
  });

  it('stays in a single column when it is told to go right or left', () => {
    expect(moveInMenu([[true, true]], { section: 0, item: 1 }, 'ArrowLeft')).toEqual({ section: 0, item: 1 });
  });

  it('goes nowhere in a menu without an enabled item', () => {
    for (const key of ['ArrowDown', 'ArrowUp', 'ArrowLeft', 'ArrowRight', 'Home', 'End'] as const) {
      expect(moveInMenu([[false], []], null, key)).toBeNull();
    }
  });
});

describe('isMenuKey', () => {
  it('names the keys that move, and no other', () => {
    expect(isMenuKey('ArrowDown')).toBe(true);
    expect(isMenuKey('Home')).toBe(true);
    expect(isMenuKey('Enter')).toBe(false);
    expect(isMenuKey('a')).toBe(false);
  });
});
