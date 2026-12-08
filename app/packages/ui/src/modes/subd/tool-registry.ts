// The tools of the SubD mode by id, and the panels they stand in on the tab of the command toolbar. The frame of the
// mode knows no single tool, only this registry.
import { CURVE_TOOLS } from './tools-curves';
import { BOX_TOOL, FACE_TOOL, IMPORT_MESH_TOOL, PLANE_TOOL } from './tools-create';
import { ROUND_TOOLS } from './tools-round';
import { INTERPOLATE_TOOL, MATCH_TOOL, PULL_TOOL, THICKEN_TOOL } from './tools-surface';
import {
  BEVEL_TOOL,
  BRIDGE_TOOL,
  COLLAPSE_TOOL,
  DELETE_TOOL,
  DETACH_TOOL,
  DISSOLVE_TOOL,
  DUPLICATE_TOOL,
  EXTRUDE_TOOL,
  FILL_HOLE_TOOL,
  FLIP_TOOL,
  INSERT_LOOP_TOOL,
  INSERT_POINT_TOOL,
  INSET_TOOL,
  OFFSET_EDGES_TOOL,
  SLICE_TOOL,
  SPIN_EDGE_TOOL,
  STITCH_TOOL,
  SUBDIVIDE_TOOL,
  UNWELD_TOOL,
  WELD_BY_DISTANCE_TOOL,
  WELD_TOOL,
} from './tools-topology';
import {
  CIRCULARIZE_TOOL,
  FLATTEN_TOOL,
  MIRROR_TOOL,
  SET_POSITION_TOOL,
  SLIDE_TOOL,
  SMOOTH_TOOL,
  STRAIGHTEN_TOOL,
  TRANSFORM_TOOL,
} from './tools-shape';
import {
  CLEAR_SYMMETRY_TOOL,
  CREASE_TOOL,
  FREEZE_TOOL,
  MIRROR_SYMMETRY_TOOL,
  RADIAL_SYMMETRY_TOOL,
  SHARPNESS_TOOL,
  UNCREASE_TOOL,
  UNFREEZE_TOOL,
} from './tools-tags';
import type { SubdState, SubdToolState } from '@purrametric/store';

import type { MessageKey } from '../../i18n/i18n';
import type { SubdTool } from './tool';

/** A panel of the SubD tab that holds tools: its name, its tools in sections, and the tools its bar shows. */
export interface ToolPanel {
  readonly id: string;
  readonly label: MessageKey;
  /** The tools of the panel in sections, which its menu shows a column each. */
  readonly sections: readonly (readonly SubdTool[])[];
  /** The ids of the tools its bar shows as buttons, in order; each is a tool of the sections. */
  readonly promoted: readonly string[];
}

/**
 * The tools in panels, in the order the tab lists them. Create holds the primitives that make a new component of the
 * cage, and the tools that make one from curves, from Faces of the model or from a file. Modify holds the edits of the
 * topology: what adds elements, what removes or joins them, and what rearranges them. Shape holds what moves the
 * vertices, and the creases and frozen vertices that hold the surface where it is. Symmetry holds the live symmetry.
 */
export const TOOL_PANELS: readonly ToolPanel[] = [
  {
    id: 'create',
    label: 'panel.create',
    sections: [
      [BOX_TOOL, PLANE_TOOL, ...ROUND_TOOLS],
      [...CURVE_TOOLS, IMPORT_MESH_TOOL],
    ],
    promoted: ['box', 'sphere', 'cylinder'],
  },
  {
    id: 'modify',
    label: 'panel.modify',
    sections: [
      [
        FACE_TOOL,
        EXTRUDE_TOOL,
        INSET_TOOL,
        INSERT_LOOP_TOOL,
        OFFSET_EDGES_TOOL,
        INSERT_POINT_TOOL,
        SLICE_TOOL,
        SUBDIVIDE_TOOL,
        BEVEL_TOOL,
        BRIDGE_TOOL,
        THICKEN_TOOL,
      ],
      [
        DELETE_TOOL,
        DISSOLVE_TOOL,
        COLLAPSE_TOOL,
        FILL_HOLE_TOOL,
        WELD_TOOL,
        WELD_BY_DISTANCE_TOOL,
        STITCH_TOOL,
        UNWELD_TOOL,
      ],
      [SPIN_EDGE_TOOL, DUPLICATE_TOOL, DETACH_TOOL, FLIP_TOOL],
    ],
    promoted: ['extrude', 'insertLoop', 'bevel'],
  },
  {
    id: 'shape',
    label: 'panel.shape',
    sections: [
      [TRANSFORM_TOOL, SLIDE_TOOL, SMOOTH_TOOL, FLATTEN_TOOL, STRAIGHTEN_TOOL, CIRCULARIZE_TOOL, SET_POSITION_TOOL],
      [PULL_TOOL, MATCH_TOOL, INTERPOLATE_TOOL, MIRROR_TOOL],
      [CREASE_TOOL, UNCREASE_TOOL, SHARPNESS_TOOL, FREEZE_TOOL, UNFREEZE_TOOL],
    ],
    promoted: ['transform', 'smooth', 'crease'],
  },
  {
    id: 'symmetry',
    label: 'panel.symmetry',
    sections: [[MIRROR_SYMMETRY_TOOL, RADIAL_SYMMETRY_TOOL, CLEAR_SYMMETRY_TOOL]],
    promoted: ['mirrorSymmetry'],
  },
];

/** Every tool, in the order of the tab. */
export const SUBD_TOOLS: readonly SubdTool[] = TOOL_PANELS.flatMap((entry) => entry.sections.flat());

const BY_ID = new Map(SUBD_TOOLS.map((tool) => [tool.id, tool]));

/**
 * The tool with an id.
 *
 * # Preconditions
 * `id` is the id of a tool of the registry.
 */
export function toolById(id: string): SubdTool {
  const found = BY_ID.get(id);
  if (found === undefined) {
    throw new Error(`no SubD tool ${id}`);
  }
  return found;
}

/** The tool the open cage has chosen, with its state. */
export function activeTool(open: SubdState): { readonly tool: SubdTool; readonly state: SubdToolState } | null {
  return open.tool === null ? null : { tool: toolById(open.tool.id), state: open.tool };
}
