// The GPU's copy of the marks of the analyses: per style its segments, drawn by the line program in the style's colour
// and width, per colour of areas its corner records, drawn translucent, and one slot state for all of them (marks have
// no emphasis).
import type { MarkStyle, Rgba } from '../api';
import type { MarkGeometry } from '../scene/marks';
import { SegmentBuffer, SlotStateTexture, VertexBuffer } from './gpu-buffers';

/** The marks of one style on the GPU. */
export interface MarkLayerBuffers {
  readonly style: MarkStyle;
  readonly segments: SegmentBuffer;
}

/** The areas of one colour on the GPU. */
export interface MarkAreaBuffers {
  readonly color: Rgba;
  readonly behind: 'hidden' | 'faint';
  readonly triangles: VertexBuffer;
}

/**
 * The marks on the GPU. Invariant: the layers hold the marks last uploaded, one per style, and the areas one per
 * colour; the state of slot 0, the only slot, is no emphasis.
 */
export class MarkBuffers {
  private current: readonly MarkLayerBuffers[] = [];
  private currentAreas: readonly MarkAreaBuffers[] = [];
  readonly states: SlotStateTexture;

  constructor(private readonly gl: WebGL2RenderingContext) {
    this.states = new SlotStateTexture(gl);
  }

  /** The styles with their segments, in their order. */
  get layers(): readonly MarkLayerBuffers[] {
    return this.current;
  }

  /** The colours of areas with their triangles, in their order. */
  get areas(): readonly MarkAreaBuffers[] {
    return this.currentAreas;
  }

  /**
   * Replaces the marks.
   *
   * # Cost
   * One upload of the segments of each style and the corners of each colour of areas; the buffers of the marks before
   * are released.
   */
  upload(geometry: MarkGeometry): void {
    this.releaseLayers();
    this.current = geometry.layers.map((layer) => {
      const segments = new SegmentBuffer(this.gl);
      segments.upload(layer.segments, layer.segmentCount);
      return { style: layer.style, segments };
    });
    this.currentAreas = geometry.areas.map((area) => {
      const triangles = new VertexBuffer(this.gl, 'corners');
      triangles.upload(area.corners, area.cornerCount);
      return { color: area.color, behind: area.behind, triangles };
    });
  }

  /** Releases the GPU resources. */
  dispose(): void {
    this.releaseLayers();
    this.states.dispose();
  }

  private releaseLayers(): void {
    for (const layer of this.current) {
      layer.segments.dispose();
    }
    for (const area of this.currentAreas) {
      area.triangles.dispose();
    }
    this.current = [];
    this.currentAreas = [];
  }
}
