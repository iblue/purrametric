// The commands last run from the menus of the panels: setting, reading, and reading back what was kept.
import { describe, expect, it } from 'vitest';

import { NO_RECENT_COMMANDS, parseRecentCommands, recentCommand, withRecentCommand } from './recent-commands';

describe('recentCommand and withRecentCommand', () => {
  it('know no command of a panel until one was run from its menu', () => {
    expect(recentCommand(NO_RECENT_COMMANDS, 'subd', 'create')).toBeUndefined();
  });

  it('keep a command per panel and per tab, replacing the one before', () => {
    const first = withRecentCommand(NO_RECENT_COMMANDS, 'subd', 'create', 'subd.torus');
    const more = withRecentCommand(
      withRecentCommand(first, 'subd', 'modify', 'subd.bevel'),
      'features',
      'create',
      'loft',
    );
    expect(recentCommand(more, 'subd', 'create')).toBe('subd.torus');
    expect(recentCommand(more, 'subd', 'modify')).toBe('subd.bevel');
    expect(recentCommand(more, 'features', 'create')).toBe('loft');
    expect(recentCommand(withRecentCommand(more, 'subd', 'create', 'subd.cone'), 'subd', 'create')).toBe('subd.cone');
  });

  it('leave the commands they were given as they are', () => {
    const first = withRecentCommand(NO_RECENT_COMMANDS, 'subd', 'create', 'subd.torus');
    withRecentCommand(first, 'subd', 'create', 'subd.cone');
    expect(recentCommand(first, 'subd', 'create')).toBe('subd.torus');
    expect(NO_RECENT_COMMANDS).toEqual({});
  });
});

describe('parseRecentCommands', () => {
  it('reads back what was kept', () => {
    const kept = withRecentCommand(NO_RECENT_COMMANDS, 'sketch', 'draw', 'tool.arc');
    expect(parseRecentCommands(JSON.stringify(kept))).toEqual(kept);
  });

  it('is none for what is not stored, is no JSON, or has another shape', () => {
    expect(parseRecentCommands(null)).toEqual({});
    expect(parseRecentCommands('{')).toEqual({});
    expect(parseRecentCommands('[]')).toEqual({});
    expect(parseRecentCommands('"text"')).toEqual({});
    expect(parseRecentCommands('{"subd": "create"}')).toEqual({});
    expect(parseRecentCommands('{"subd": {"create": 3}}')).toEqual({});
    expect(parseRecentCommands('{"subd": []}')).toEqual({});
  });
});
