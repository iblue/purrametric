// The commands of the SubD tab of the command toolbar: a command per tool, the selection kinds, the selection queries,
// the display, Check, the export of the mesh, applying and ending a tool, and the commands that end the mode. Each says
// whether it is enabled for what is selected; the frame lists them by id.
import type { SubdExport } from '@purrametric/protocol';
import { isReady, type SubdState } from '@purrametric/store';

import {
  type Command,
  command,
  type CommandContext,
  ctrl,
  DELETE_KEY,
  entriesTaken,
  key,
  offerFile,
} from '../../commands/command';
import { type CommandPanel, panel } from '../../commands/panel';
import type { MessageKey } from '../../i18n/i18n';
import type { IconName } from '../../icons';
import { messageKey } from './keys';
import { canAsk, QUERY_COMMANDS, selectBy, SIMILAR_COMMANDS } from './queries';
import { applyTool, endTool, finishWithTool, startTool, toolEnabled } from './tool-run';
import { SUBD_TOOLS, TOOL_PANELS, toolById } from './tool-registry';

/** The open cage of the context, or none. */
function openCage({ state }: CommandContext): SubdState | null {
  return state.mode.kind === 'subd' ? state.subd : null;
}

/** The label and the tip of a command of the tab by the id it is named by in the dictionaries. */
function texts(name: string): { readonly label: MessageKey; readonly tip: MessageKey } {
  return { label: messageKey(`subd.cmd.${name}`), tip: messageKey(`subd.tip.${name}`) };
}

/** The shortcuts of the tools and queries that have one. */
const SHORTCUTS: Readonly<Record<string, ReturnType<typeof key>>> = { delete: key(DELETE_KEY), selectAll: ctrl('a') };

/** The command that chooses a tool, outside the mode (if it creates) or inside it. */
function toolCommand(tool: (typeof SUBD_TOOLS)[number]): Command {
  const shortcut = SHORTCUTS[tool.id];
  return command({
    id: `subd.${tool.id}`,
    icon: tool.icon,
    ...texts(tool.id),
    ...(shortcut === undefined ? {} : { shortcut }),
    enabled: ({ state }) => toolEnabled(state, tool),
    active: (context) => openCage(context)?.tool?.id === tool.id,
    run: ({ app, ui }) => void startTool(app, ui, tool),
  });
}

/** The command of a selection query. */
const QUERY_CLASSES: readonly Command[] = QUERY_COMMANDS.map((query) =>
  command({
    id: `subd.${query.id}`,
    icon: iconOf(query.id),
    ...texts(query.id),
    ...(SHORTCUTS[query.id] !== undefined && { shortcut: SHORTCUTS[query.id] }),
    enabled(context) {
      const open = openCage(context);
      return open !== null && canAsk(query, { selection: [...open.selection.values()], kinds: open.kinds });
    },
    run({ app, state }) {
      const open = state.subd;
      if (open !== null) {
        void selectBy(app, query.queries({ selection: [...open.selection.values()], kinds: open.kinds }), query.how);
      }
    },
  }),
);

/** The icon of a command that is no tool, by its id. */
function iconOf(id: string): IconName {
  const named: Readonly<Record<string, IconName>> = {
    loop: 'subdLoop',
    ring: 'subdRing',
    faceLoop: 'subdLoop',
    grow: 'subdGrow',
    shrink: 'subdShrink',
    between: 'subdBetween',
    linked: 'subdLinked',
    selectAll: 'subdAll',
    invert: 'subdInvert',
  };
  return named[id] ?? 'subdAll';
}

/** The commands of Select Similar. */
const SIMILAR: readonly Command[] = SIMILAR_COMMANDS.map(({ id, kind }) =>
  command({
    id: `subd.${id}`,
    icon: 'subdSimilar',
    ...texts(id),
    enabled: (context) => openCage(context) !== null,
    run: ({ app }) => void selectBy(app, [{ type: 'similar', kind }], 'replace'),
  }),
);

/** The kinds of elements a click selects, with the command that switches each. */
const KIND_COMMANDS: readonly Command[] = (
  [
    ['kindVertices', 'vertices', 'subdVertices'],
    ['kindEdges', 'edges', 'subdEdges'],
    ['kindFaces', 'faces', 'subdFaces'],
  ] as const
).map(([id, kind, icon]) =>
  command({
    id: `subd.${id}`,
    icon,
    ...texts(id),
    enabled: (context) => openCage(context) !== null,
    active: (context) => openCage(context)?.kinds[kind] === true,
    run({ app, state }) {
      const kinds = state.subd?.kinds;
      if (kinds !== undefined) {
        app.actions.setSubdKinds({ ...kinds, [kind]: !kinds[kind] });
      }
    },
  }),
);

/** The displays of the cage and its surface, with the keys that choose them. */
const DISPLAYS = [
  { display: 'box', id: 'displayBox', icon: 'subdDisplayBox', shortcut: key('1') },
  { display: 'both', id: 'displayBoth', icon: 'subdDisplayBoth', shortcut: key('2') },
  { display: 'smooth', id: 'displaySmooth', icon: 'subdDisplaySmooth', shortcut: key('3') },
] as const;

/** The commands that choose the display. */
const DISPLAY_COMMANDS: readonly Command[] = DISPLAYS.map(({ display, id, icon, shortcut }) =>
  command({
    id: `subd.${id}`,
    icon,
    ...texts(id),
    shortcut,
    enabled: (context) => openCage(context) !== null,
    active: (context) => openCage(context)?.display === display,
    run: ({ app }) => app.actions.setSubdDisplay(display),
  }),
);

/** Saves the cage or the mesh of the surface as the kernel writes it, as a file the user saves. */
async function exportMesh(context: CommandContext, what: SubdExport, fileName: string): Promise<void> {
  const content = await context.app.actions.exportSubdMesh(what);
  if (content !== null) {
    await offerFile(context, content, fileName);
  }
}

/** The commands that save the cage or the mesh of the surface as an OBJ file. */
const EXPORT_COMMANDS: readonly Command[] = (
  [
    ['exportCage', 'cage', 'cage.obj'],
    ['exportSurface', 'surface', 'surface.obj'],
  ] as const satisfies readonly (readonly [string, SubdExport, string])[]
).map(([id, what, fileName]) =>
  command({
    id: `subd.${id}`,
    icon: 'subdExport',
    ...texts(id),
    enabled: (context) => openCage(context) !== null,
    run: (context) => void exportMesh(context, what, fileName),
  }),
);

/** The commands of the tool that is chosen: apply it, and end it. */
const TOOL_STATE_COMMANDS: readonly Command[] = [
  command({
    id: 'subd.apply',
    icon: 'ok',
    ...texts('apply'),
    enabled(context) {
      const open = openCage(context);
      return open?.tool != null && toolEnabled(context.state, toolById(open.tool.id)) && entriesTaken(context.uiState);
    },
    run: ({ app }) => void applyTool(app),
  }),
  command({
    id: 'subd.endTool',
    icon: 'cancel',
    ...texts('endTool'),
    enabled: (context) => openCage(context)?.tool != null,
    run: ({ app, ui }) => void endTool(app, ui),
  }),
];

/** Check: counts and lists what the conversion refuses or warns about. */
const CHECK: Command = command({
  id: 'subd.check',
  icon: 'subdCheck',
  ...texts('check'),
  enabled: (context) => openCage(context) !== null,
  run: ({ app }) => void app.actions.checkSubd(),
});

/** The commands that end the mode: Finish writes the cage into the feature, Cancel drops the edits. */
const END_COMMANDS: readonly Command[] = [
  command({
    id: 'finishSubd',
    icon: 'ok',
    ...texts('finish'),
    enabled: (context) => openCage(context) !== null && isReady(context.state),
    run: ({ app }) => void finishWithTool(app),
  }),
  command({
    id: 'cancelSubd',
    icon: 'cancel',
    ...texts('cancel'),
    enabled: (context) => openCage(context) !== null,
    run: ({ app }) => void app.actions.cancelSubd(),
  }),
];

/** Every command of the SubD mode that the registry of commands lists. */
export const SUBD_COMMANDS: readonly Command[] = [
  ...SUBD_TOOLS.map(toolCommand),
  ...TOOL_STATE_COMMANDS,
  ...KIND_COMMANDS,
  ...QUERY_CLASSES,
  ...SIMILAR,
  ...DISPLAY_COMMANDS,
  CHECK,
  ...EXPORT_COMMANDS,
  ...END_COMMANDS,
];

/**
 * The panels of the tab, in order: the cage (edit it, finish it), the panels of tools (see `TOOL_PANELS`), the
 * selection (the kinds of elements a click selects, which the bar shows as one control, and the queries and Select
 * Similar, which the menu adds), the display, and Check with the export.
 */
export const SUBD_TAB_PANELS: readonly CommandPanel[] = [
  panel({
    id: 'cage',
    label: 'panel.cage',
    sections: [['editSubd', 'finishSubd']],
    promoted: ['editSubd', 'finishSubd'],
  }),
  ...TOOL_PANELS.map((entry) =>
    panel({
      id: entry.id,
      label: entry.label,
      sections: entry.sections.map((section) => section.map((tool) => `subd.${tool.id}`)),
      promoted: entry.promoted.map((id) => `subd.${id}`),
    }),
  ),
  panel({
    id: 'select',
    label: 'panel.select',
    sections: [
      KIND_COMMANDS.map((entry) => entry.id),
      QUERY_CLASSES.map((entry) => entry.id),
      SIMILAR.map((entry) => entry.id),
    ],
    promoted: KIND_COMMANDS.map((entry) => entry.id),
    look: 'segmented',
  }),
  panel({
    id: 'display',
    label: 'panel.display',
    sections: [DISPLAY_COMMANDS.map((entry) => entry.id)],
    promoted: DISPLAY_COMMANDS.map((entry) => entry.id),
    look: 'segmented',
  }),
  panel({
    id: 'inspect',
    label: 'panel.inspect',
    sections: [[CHECK.id], EXPORT_COMMANDS.map((entry) => entry.id)],
    promoted: [CHECK.id],
  }),
];
