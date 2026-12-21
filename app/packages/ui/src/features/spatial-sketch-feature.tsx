// The 3D sketch: a sketch in the space of the part, whose points have three coordinates in the frame of the world. It
// has no parameters: its command creates one and opens it in the sketcher, which places points on the work planes of
// the frame; an existing one opens in the sketcher too. Editing, hiding and showing it are the commands of a sketch.
import { command, inModel } from '../commands/command';
import { type FeatureModule, ghostPreview, noNumbers, ON_BOTH_TABS } from './feature-module';
import { openSketcher } from './sketch-feature';

/** The page of a 3D sketch: it has nothing to set. */
function SpatialSketchPage() {
  return null;
}

/** The 3D sketch in the registry. */
export const SPATIAL_SKETCH_FEATURE: FeatureModule<'spatialSketch'> = {
  kind: 'spatialSketch',
  icon: 'spatialSketch',
  label: 'token.SpatialSketch',
  numbers: noNumbers,
  fields: () => [],
  // Its geometry comes from its content, which no page changes; there is nothing to preview.
  previewable: () => false,
  previewModes: false,
  kernelDecides: false,
  focus: null,
  complete: () => true,
  Page: SpatialSketchPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'spatialSketch',
      icon: 'spatialSketch',
      label: 'token.SpatialSketch',
      tip: 'tip.spatialSketch',
      enabled: inModel,
      run({ app, ui }) {
        ui.setState({ sketchTool: 'select' });
        // Nothing to set: the feature is inserted at once, and the new sketch opens.
        app.actions.beginFeature({ type: 'spatialSketch' }, null, false);
        void app.actions.commitFeature();
      },
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['spatialSketch'],
  group: 'sketches',
  tabs: ON_BOTH_TABS,
  // Edit, transform, copy, hide and show are the commands of a sketch, which act on a sketch of every kind.
  treeMenu: ['editSketch', 'transformSketch', 'copySketch', 'hideSketch', 'showSketch'],
  placement: null,
  open: openSketcher,
};
