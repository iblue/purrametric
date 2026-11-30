// The 3D sketch: a sketch in the space of the part, whose points have three coordinates in the frame of the world. It
// has no parameters: its command creates one and opens it in the sketcher, which places points on the work planes of
// the frame; an existing one opens in the sketcher too.
import { command, inModel } from '../commands/command';
import { type FeatureModule, ghostPreview, ON_BOTH_TABS } from './feature-module';
import { hideCommands, selectedOfKind } from './hiding';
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
  commands: [
    command({
      id: 'spatialSketch',
      icon: 'sketch',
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
    command({
      id: 'editSpatialSketch',
      icon: 'sketch',
      label: 'command.editSketch',
      tip: 'tip.editSketch',
      enabled: (context) => inModel(context) && selectedOfKind(context.state, 'spatialSketch') !== null,
      run({ app, ui, state }) {
        const sketch = selectedOfKind(state, 'spatialSketch');
        if (sketch) {
          openSketcher(app, ui, sketch.name);
        }
      },
    }),
    ...hideCommands(
      'spatialSketch',
      { id: 'hideSpatialSketch', label: 'command.hideSketch', tip: 'tip.hideSketch' },
      { id: 'showSpatialSketch', label: 'command.showSketch', tip: 'tip.showSketch' },
    ),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['spatialSketch'],
  tabs: ON_BOTH_TABS,
  treeMenu: ['editSpatialSketch', 'hideSpatialSketch', 'showSpatialSketch'],
  placement: null,
  open: openSketcher,
};
