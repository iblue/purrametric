// The Surface Sketch: a planar sketch on Faces that are not planar, laid flat from its origin on. An existing one
// opens in the sketcher, which edits its content on the flat; editing, hiding and showing it are the commands of a
// sketch.
import { type FeatureModule, ghostPreview } from './feature-module';
import { openSketcher } from './sketch-feature';

/** The page of a Surface Sketch: its Faces and its origin are not set on a page. */
function SurfaceSketchPage() {
  return null;
}

/** The Surface Sketch in the registry. */
export const SURFACE_SKETCH_FEATURE: FeatureModule<'surfaceSketch'> = {
  kind: 'surfaceSketch',
  icon: 'surfaceSketch',
  label: 'token.SurfaceSketch',
  fields: () => [],
  // Its geometry comes from its content, which no page changes; there is nothing to preview.
  previewable: () => false,
  previewModes: false,
  complete: () => true,
  Page: SurfaceSketchPage,
  measures: null,
  markers: null,
  // It has no command of its own: a Surface Sketch comes from the protocol or a file, and opens as a sketch.
  commands: [],
  defaultPreview: ghostPreview,
  toolbar: [],
  tabs: [],
  // Edit, hide and show are the commands of a sketch, which act on a sketch of every kind.
  treeMenu: [],
  placement: null,
  open: openSketcher,
};
