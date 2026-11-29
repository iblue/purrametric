// The 3D sketch: a sketch in the space of the part, whose points have three coordinates in the frame of the world. It
// has no parameters; an existing one opens in the sketcher. Creating one comes with the sketcher for space, which
// places points on the work planes of the frame.
import { type FeatureModule, ghostPreview, ON_BOTH_TABS } from './feature-module';
import { openSketcher } from './sketch-feature';

/** The page of a 3D sketch: it has nothing to set. */
function SpatialSketchPage() {
  return null;
}

/** The 3D sketch in the registry. */
export const SPATIAL_SKETCH_FEATURE: FeatureModule<'spatialSketch'> = {
  kind: 'spatialSketch',
  icon: 'sketch',
  label: 'token.SpatialSketch',
  fields: () => [],
  // Its geometry comes from its content, which no page changes; there is nothing to preview.
  previewable: () => false,
  previewModes: false,
  complete: () => true,
  Page: SpatialSketchPage,
  measures: null,
  markers: null,
  commands: [],
  defaultPreview: ghostPreview,
  toolbar: [],
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: openSketcher,
};
