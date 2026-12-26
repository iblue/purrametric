// The sketcher's tools by id.
import { CHAMFER_TOOL } from './chamfer-tool';
import {
  ARC_TOOL,
  CENTER_RECTANGLE_TOOL,
  CIRCLE_TOOL,
  CONIC_TOOL,
  CONTROL_POINT_SPLINE_TOOL,
  ELLIPSE_TOOL,
  LINE_TOOL,
  POINT_TOOL,
  POLYGON_TOOL,
  RECTANGLE_TOOL,
  SLOT_TOOL,
  SPLINE_TOOL,
  TANGENT_ARC_TOOL,
  TEXT_TOOL,
  THREE_POINT_ARC_TOOL,
} from './drawing-tools';
import {
  BRIDGE_TOOL,
  DIMENSION_TOOL,
  EXTEND_TOOL,
  FILLET_TOOL,
  INSERT_SPLINE_POINT_TOOL,
  SELECT_TOOL,
  SPLIT_TOOL,
  TRIM_TOOL,
} from './editing-tools';
import { MIRROR_TOOL } from './mirror-tool';
import { patternTool } from './pattern-tool';
import { instantiate, type SketchToolId, type ToolInstance } from './tools';

/** The tools that create geometry, whose entities can be construction geometry. */
export const DRAWING_TOOLS: ReadonlySet<SketchToolId> = new Set([
  'line',
  'rect',
  'centerRect',
  'slot',
  'polygon',
  'circle',
  'ellipse',
  'arc',
  'threePointArc',
  'tangentArc',
  'conic',
  'spline',
  'controlPointSpline',
  'text',
  'point',
]);

/**
 * The tools a 3D sketch has: those that make what a sketch holds in space (lines, arcs, splines of both kinds, points,
 * the fillet and the chamfer of two lines, the bridge of two ends), those that cut and extend it, inserting a point
 * into a spline, the patterns, and selecting, dragging and dimensioning. The others make shapes of a plane, or images
 * in one.
 */
export const SPATIAL_TOOLS: ReadonlySet<SketchToolId> = new Set([
  'select',
  'line',
  'arc',
  'threePointArc',
  'tangentArc',
  'spline',
  'controlPointSpline',
  'insertSplinePoint',
  'point',
  'dimension',
  'trim',
  'split',
  'extend',
  'linearPattern',
  'circularPattern',
  'curvePattern',
  'fillet',
  'chamfer',
  'bridge',
]);

/**
 * Starts a tool in its initial state.
 *
 * # Preconditions
 * None.
 */
export function createTool(id: SketchToolId): ToolInstance {
  switch (id) {
    case 'select':
      return instantiate(SELECT_TOOL);
    case 'line':
      return instantiate(LINE_TOOL);
    case 'rect':
      return instantiate(RECTANGLE_TOOL);
    case 'centerRect':
      return instantiate(CENTER_RECTANGLE_TOOL);
    case 'slot':
      return instantiate(SLOT_TOOL);
    case 'polygon':
      return instantiate(POLYGON_TOOL);
    case 'circle':
      return instantiate(CIRCLE_TOOL);
    case 'ellipse':
      return instantiate(ELLIPSE_TOOL);
    case 'arc':
      return instantiate(ARC_TOOL);
    case 'threePointArc':
      return instantiate(THREE_POINT_ARC_TOOL);
    case 'tangentArc':
      return instantiate(TANGENT_ARC_TOOL);
    case 'conic':
      return instantiate(CONIC_TOOL);
    case 'spline':
      return instantiate(SPLINE_TOOL);
    case 'controlPointSpline':
      return instantiate(CONTROL_POINT_SPLINE_TOOL);
    case 'text':
      return instantiate(TEXT_TOOL);
    case 'point':
      return instantiate(POINT_TOOL);
    case 'dimension':
      return instantiate(DIMENSION_TOOL);
    case 'trim':
      return instantiate(TRIM_TOOL);
    case 'split':
      return instantiate(SPLIT_TOOL);
    case 'insertSplinePoint':
      return instantiate(INSERT_SPLINE_POINT_TOOL);
    case 'extend':
      return instantiate(EXTEND_TOOL);
    case 'fillet':
      return instantiate(FILLET_TOOL);
    case 'chamfer':
      return instantiate(CHAMFER_TOOL);
    case 'mirror':
      return instantiate(MIRROR_TOOL);
    case 'linearPattern':
      return instantiate(patternTool('linear'));
    case 'circularPattern':
      return instantiate(patternTool('circular'));
    case 'curvePattern':
      return instantiate(patternTool('curve'));
    case 'bridge':
      return instantiate(BRIDGE_TOOL);
  }
}
