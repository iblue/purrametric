// The values the caller of the cage layer writes into the byte arrays of a cage (see `CageData`): the kinds of edges and
// the bits of the tags of vertices, edges and faces.

/** The kind of an edge that is not creased: it takes part in the smooth surface as the cage gives it. */
export const CAGE_EDGE_SMOOTH = 0;

/** The kind of an edge with a crease of a sharpness between 0 and 1, which the surface softens (see `CageEdges`). */
export const CAGE_EDGE_SEMI_SHARP = 1;

/** The kind of an edge with a full crease: the surface has a sharp edge along it. */
export const CAGE_EDGE_CREASE = 2;

/** The kind of an edge with a face on one side only: the border of an open cage. */
export const CAGE_EDGE_BOUNDARY = 3;

/** The number of kinds of edges; the kinds are 0 … `CAGE_EDGE_KINDS − 1`. */
export const CAGE_EDGE_KINDS = 4;

/** The tag of a vertex that is a corner of the surface: a point where the surface does not smooth. */
export const CAGE_VERTEX_CORNER = 1;

/** The tag of a vertex that is frozen: no tool moves it. */
export const CAGE_VERTEX_FROZEN = 2;

/** The tag of a vertex that lies on a plane of symmetry. */
export const CAGE_VERTEX_ON_PLANE = 4;

/** The tag of a vertex, edge or face that is the image of a symmetry of the cage: it is drawn dimmed. */
export const CAGE_IMAGE = 8;
