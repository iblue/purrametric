// The tools that add faces to the cage: the primitives Box and Plane, one Face through chosen vertices, and the faces of
// an OBJ file. Outside the mode a command of them inserts the feature first; inside, each adds a component.
import type { Revived, SubdAnchor, SubdFacePoint } from '@purrametric/protocol';

import {
  choiceParameter,
  chosenPlane,
  countParameter,
  flagParameter,
  lengthParameter,
  optionsOf,
  planeParameters,
} from './tool-parts';
import { flagOf, numberOf, textOf, type SubdTool } from './tool';

/** The size a new primitive has, in mm: large enough to be seen in the standard view, small against the model space. */
export const PRIMITIVE_SIZE = 20;

/** The faces per direction a new primitive has: two, so that a face of it can be moved without moving a whole side. */
export const PRIMITIVE_FACES = 2;

/** The most faces per direction of a primitive: a cage of 10⁴ faces is the large one the costs are stated for. */
export const PRIMITIVE_FACES_MAX = 64;

/** The anchors of a primitive. */
const ANCHORS: readonly Revived<SubdAnchor>[] = ['centre', 'corner'];

/** The anchor a text names; the centre if it names none. */
function anchorOf(text: string): Revived<SubdAnchor> {
  return ANCHORS.find((anchor) => anchor === text) ?? 'centre';
}

/** The tool Box: a closed box of quads. */
export const BOX_TOOL: SubdTool = {
  id: 'box',
  creates: true,
  icon: 'subdBox',
  needs: [{}],
  preview: true,
  parameters: [
    ...planeParameters(),
    choiceParameter('anchor', 'subd.param.anchor', optionsOf('anchor', ANCHORS)),
    lengthParameter('length', 'subd.param.length', PRIMITIVE_SIZE),
    lengthParameter('width', 'subd.param.width', PRIMITIVE_SIZE),
    lengthParameter('height', 'subd.param.height', PRIMITIVE_SIZE),
    countParameter('facesLength', 'subd.param.facesLength', PRIMITIVE_FACES, 1, PRIMITIVE_FACES_MAX),
    countParameter('facesWidth', 'subd.param.facesWidth', PRIMITIVE_FACES, 1, PRIMITIVE_FACES_MAX),
    countParameter('facesHeight', 'subd.param.facesHeight', PRIMITIVE_FACES, 1, PRIMITIVE_FACES_MAX),
  ],
  build(_selected, values, context) {
    const frame = chosenPlane(values, context);
    if (frame === null) {
      return null;
    }
    return [
      {
        type: 'box',
        placement: { frame, anchor: anchorOf(textOf(values, 'anchor')) },
        length: numberOf(values, 'length'),
        width: numberOf(values, 'width'),
        height: numberOf(values, 'height'),
        faces: [numberOf(values, 'facesLength'), numberOf(values, 'facesWidth'), numberOf(values, 'facesHeight')],
      },
    ];
  },
};

/** The tool Plane: an open rectangle of quads. */
export const PLANE_TOOL: SubdTool = {
  id: 'plane',
  creates: true,
  icon: 'subdPlane',
  needs: [{}],
  preview: true,
  parameters: [
    ...planeParameters(),
    choiceParameter('anchor', 'subd.param.anchor', optionsOf('anchor', ANCHORS)),
    lengthParameter('length', 'subd.param.length', PRIMITIVE_SIZE),
    lengthParameter('width', 'subd.param.width', PRIMITIVE_SIZE),
    countParameter('facesLength', 'subd.param.facesLength', PRIMITIVE_FACES, 1, PRIMITIVE_FACES_MAX),
    countParameter('facesWidth', 'subd.param.facesWidth', PRIMITIVE_FACES, 1, PRIMITIVE_FACES_MAX),
  ],
  build(_selected, values, context) {
    const frame = chosenPlane(values, context);
    if (frame === null) {
      return null;
    }
    return [
      {
        type: 'plane',
        placement: { frame, anchor: anchorOf(textOf(values, 'anchor')) },
        length: numberOf(values, 'length'),
        width: numberOf(values, 'width'),
        faces: [numberOf(values, 'facesLength'), numberOf(values, 'facesWidth')],
      },
    ];
  },
};

/** The fewest corners of a face. */
export const FACE_CORNERS_MIN = 3;

/**
 * The tool Face: one face through the selected vertices, in the order they were selected. A vertex of the cage is a
 * corner of it; whether the face fits (an edge would get a third face, it would run against its neighbour) is the
 * kernel's decision.
 */
export const FACE_TOOL: SubdTool = {
  id: 'face',
  creates: false,
  icon: 'subdFace',
  needs: [{ vertex: { min: FACE_CORNERS_MIN } }],
  preview: false,
  parameters: [],
  build(selected) {
    const points: Revived<SubdFacePoint>[] = selected.vertex.map((vertex) => ({ type: 'vertex', vertex }));
    return points.length < FACE_CORNERS_MIN ? null : [{ type: 'face', points }];
  },
};

/** The extension of the OBJ files Import Mesh offers to read. */
export const OBJ_FILE_EXTENSION = '.obj';

/** The tool Import Mesh: the faces of an OBJ file become components of the cage. */
export const IMPORT_MESH_TOOL: SubdTool = {
  id: 'importMesh',
  creates: true,
  icon: 'subdImport',
  needs: [{}],
  preview: false,
  parameters: [
    { kind: 'file', id: 'text', label: 'subd.param.file', hint: 'subd.hint.chooseFile', accept: OBJ_FILE_EXTENSION },
    flagParameter('creases', 'subd.param.unweldedCreases'),
  ],
  build(_selected, values) {
    const text = textOf(values, 'text');
    return text === '' ? null : [{ type: 'importMesh', text, creasesAtUnweldedEdges: flagOf(values, 'creases') }];
  },
};
