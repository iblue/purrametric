// The round primitives: Disc, Cylinder, Cone, Sphere, Quadball and Torus. Each adds a component to the cage whose limit
// surface has the nominal size. Outside the mode a command of them inserts the feature first, as Box and Plane do; the
// frame of a primitive is the base plane of its parameters moved along its normal, and its axis is the normal.
import type { Revived, SubdCaps } from '@purrametric/protocol';

import { chosenPlane, countParameter, flagParameter, lengthParameter, planeParameters } from './tool-parts';
import { flagOf, numberOf, type SubdTool, type Values } from './tool';
import { PRIMITIVE_FACES_MAX, PRIMITIVE_SIZE } from './tools-create';

/** The faces around the axis a new round primitive has: sixteen, which the limit solve keeps within 10⁻³ of the circle. */
export const FACES_AROUND = 16;

/** The fewest faces around an axis a round primitive takes (`FACES_AROUND_MIN` of the kernel's cage). */
export const FACES_AROUND_MIN = 3;

/** The fewest faces from pole to pole of a sphere: two, a fan at each pole and nothing between. */
export const POLE_TO_POLE_MIN = 2;

/** The faces along the axis of a new tube or cone: two, so that a ring can be moved without moving the whole side. */
export const FACES_ALONG = 2;

/** The faces from pole to pole of a new sphere: half of those around, so that the faces are about as long as wide. */
export const FACES_POLE_TO_POLE = 8;

/** The rings of quads a new disc or cap has between its middle and its rim. */
export const RINGS = 2;

/** The faces per side of the cube of a new Quadball. */
export const QUADBALL_FACES = 3;

/** The radius of a new round primitive: half the size of a new box. */
export const PRIMITIVE_RADIUS = PRIMITIVE_SIZE / 2;

/** The radius of the tube of a new torus: a fifth of the radius of the circle it is centred on. */
export const TORUS_MINOR_RADIUS = PRIMITIVE_RADIUS / 5;

/** The radius of the far end of a new cone: none, so that it ends in a tip. */
const CONE_TIP_RADIUS = 0;

/** The radii at the ends of a new cone: the radius of a new primitive at the base, a tip at the top. */
const CONE_RADII = [PRIMITIVE_RADIUS, CONE_TIP_RADIUS] as const;

/** The caps a cylinder or cone starts with: both ends closed. */
const CLOSED_ENDS = true;

/** The frame of the plane the values choose, or none before the kernel has told the base planes. */
function frameOf(values: Values, context: Parameters<SubdTool['build']>[2]) {
  return chosenPlane(values, context);
}

/** The ends the values close. */
function capsOf(values: Values): Revived<SubdCaps> {
  return { bottom: flagOf(values, 'capBottom'), top: flagOf(values, 'capTop') };
}

/** The parameters of the faces around the axis. */
const around = () =>
  countParameter('around', 'subd.param.facesAround', FACES_AROUND, FACES_AROUND_MIN, PRIMITIVE_FACES_MAX);

/** The parameters of the caps of a tube or a cone and the rings of their discs. */
const capParameters = () => [
  flagParameter('capBottom', 'subd.param.capBottom', CLOSED_ENDS),
  flagParameter('capTop', 'subd.param.capTop', CLOSED_ENDS),
  countParameter('capRings', 'subd.param.capRings', RINGS, 1, PRIMITIVE_FACES_MAX),
];

/** The tool Disc: an open disc of quads, with or without a hole. */
export const DISC_TOOL: SubdTool = {
  id: 'disc',
  creates: true,
  icon: 'subdDisc',
  needs: [{}],
  preview: true,
  parameters: [
    ...planeParameters(),
    lengthParameter('radius', 'subd.param.radius', PRIMITIVE_RADIUS),
    lengthParameter('innerRadius', 'subd.param.innerRadius', 0, 'nonNegative'),
    around(),
    countParameter('rings', 'subd.param.rings', RINGS, 1, PRIMITIVE_FACES_MAX),
  ],
  build(_selected, values, context) {
    const frame = frameOf(values, context);
    return frame === null
      ? null
      : [
          {
            type: 'disc',
            frame,
            radius: numberOf(values, 'radius'),
            innerRadius: numberOf(values, 'innerRadius'),
            facesAround: numberOf(values, 'around'),
            rings: numberOf(values, 'rings'),
          },
        ];
  },
};

/** The tool Cylinder: a tube of quads, its ends open or capped. */
export const CYLINDER_TOOL: SubdTool = {
  id: 'cylinder',
  creates: true,
  icon: 'subdCylinder',
  needs: [{}],
  preview: true,
  parameters: [
    ...planeParameters(),
    lengthParameter('radius', 'subd.param.radius', PRIMITIVE_RADIUS),
    lengthParameter('height', 'subd.param.height', PRIMITIVE_SIZE),
    around(),
    countParameter('along', 'subd.param.facesAlong', FACES_ALONG, 1, PRIMITIVE_FACES_MAX),
    ...capParameters(),
  ],
  build(_selected, values, context) {
    const frame = frameOf(values, context);
    return frame === null
      ? null
      : [
          {
            type: 'cylinder',
            frame,
            radius: numberOf(values, 'radius'),
            height: numberOf(values, 'height'),
            faces: [numberOf(values, 'around'), numberOf(values, 'along')],
            caps: capsOf(values),
            capRings: numberOf(values, 'capRings'),
          },
        ];
  },
};

/** The tool Cone: a cone or a truncated cone of quads, its ends open or capped. */
export const CONE_TOOL: SubdTool = {
  id: 'cone',
  creates: true,
  icon: 'subdCone',
  needs: [{}],
  preview: true,
  parameters: [
    ...planeParameters(),
    lengthParameter('radiusBottom', 'subd.param.radiusBottom', CONE_RADII[0], 'nonNegative'),
    lengthParameter('radiusTop', 'subd.param.radiusTop', CONE_RADII[1], 'nonNegative'),
    lengthParameter('height', 'subd.param.height', PRIMITIVE_SIZE),
    around(),
    countParameter('along', 'subd.param.facesAlong', FACES_ALONG, 1, PRIMITIVE_FACES_MAX),
    ...capParameters(),
  ],
  build(_selected, values, context) {
    const frame = frameOf(values, context);
    return frame === null
      ? null
      : [
          {
            type: 'cone',
            frame,
            radii: [numberOf(values, 'radiusBottom'), numberOf(values, 'radiusTop')],
            height: numberOf(values, 'height'),
            faces: [numberOf(values, 'around'), numberOf(values, 'along')],
            caps: capsOf(values),
            capRings: numberOf(values, 'capRings'),
          },
        ];
  },
};

/** The tool Sphere: a sphere with a fan of triangles at each pole. */
export const SPHERE_TOOL: SubdTool = {
  id: 'sphere',
  creates: true,
  icon: 'subdSphere',
  needs: [{}],
  preview: true,
  parameters: [
    ...planeParameters(),
    lengthParameter('radius', 'subd.param.radius', PRIMITIVE_RADIUS),
    around(),
    countParameter('along', 'subd.param.facesPoleToPole', FACES_POLE_TO_POLE, POLE_TO_POLE_MIN, PRIMITIVE_FACES_MAX),
  ],
  build(_selected, values, context) {
    const frame = frameOf(values, context);
    return frame === null
      ? null
      : [
          {
            type: 'sphere',
            frame,
            radius: numberOf(values, 'radius'),
            faces: [numberOf(values, 'around'), numberOf(values, 'along')],
          },
        ];
  },
};

/** The tool Quadball: a sphere of quads only, a cube pushed onto the sphere. */
export const QUADBALL_TOOL: SubdTool = {
  id: 'quadball',
  creates: true,
  icon: 'subdQuadball',
  needs: [{}],
  preview: true,
  parameters: [
    ...planeParameters(),
    lengthParameter('radius', 'subd.param.radius', PRIMITIVE_RADIUS),
    countParameter('faces', 'subd.param.facesPerSide', QUADBALL_FACES, 1, PRIMITIVE_FACES_MAX),
  ],
  build(_selected, values, context) {
    const frame = frameOf(values, context);
    return frame === null
      ? null
      : [{ type: 'quadball', frame, radius: numberOf(values, 'radius'), faces: numberOf(values, 'faces') }];
  },
};

/** The tool Torus: a closed torus of quads. */
export const TORUS_TOOL: SubdTool = {
  id: 'torus',
  creates: true,
  icon: 'subdTorus',
  needs: [{}],
  preview: true,
  parameters: [
    ...planeParameters(),
    lengthParameter('majorRadius', 'subd.param.majorRadius', PRIMITIVE_RADIUS),
    lengthParameter('minorRadius', 'subd.param.minorRadius', TORUS_MINOR_RADIUS),
    around(),
    countParameter('tube', 'subd.param.facesAroundTube', FACES_POLE_TO_POLE, FACES_AROUND_MIN, PRIMITIVE_FACES_MAX),
  ],
  build(_selected, values, context) {
    const frame = frameOf(values, context);
    return frame === null
      ? null
      : [
          {
            type: 'torus',
            frame,
            majorRadius: numberOf(values, 'majorRadius'),
            minorRadius: numberOf(values, 'minorRadius'),
            faces: [numberOf(values, 'around'), numberOf(values, 'tube')],
          },
        ];
  },
};

/** Every round primitive, in the order of the tab. */
export const ROUND_TOOLS: readonly SubdTool[] = [
  DISC_TOOL,
  CYLINDER_TOOL,
  CONE_TOOL,
  SPHERE_TOOL,
  QUADBALL_TOOL,
  TORUS_TOOL,
];
