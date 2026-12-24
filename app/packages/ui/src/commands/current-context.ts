// The keyboard shortcuts of the commands.
import { type CommandContext, inTurnOf, type KeyPress, matches } from './command';
import { COMMANDS } from './registry';

/**
 * Runs the first enabled command whose shortcut a key press is. While clicks in the open sketch wait for the kernel, which
 * command that is shows once they are taken: a selection that waits may enable another one. A command that is independent
 * of the sketch runs at once.
 *
 * # Errors
 * Returns false if no enabled command has the shortcut; true for a press that waits, which is the sketch's.
 */
export function runShortcut(press: KeyPress, context: CommandContext): boolean {
  const pressed = COMMANDS.filter(({ shortcut }) => shortcut !== null && matches(shortcut, press));
  if (pressed.length === 0) {
    return false;
  }
  const independent = pressed.find((candidate) => candidate.independent && candidate.enabled(context));
  if (independent) {
    independent.run(context);
    return true;
  }
  const answers: boolean[] = [];
  inTurnOf(context, (now) => {
    const command = pressed.find((candidate) => candidate.enabled(now));
    command?.run(now);
    answers.push(command !== undefined);
  });
  // No answer yet: the press waits.
  return answers[0] ?? true;
}
