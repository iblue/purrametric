// The GPU's copy of the marks of the analyses: per style its segments, drawn by the line program in the style's colour
// and width, and one slot state for all of them (marks have no emphasis).
import type { MarkStyle } from '../api';
import type { MarkGeometry } from '../scene/marks';
import { SegmentBuffer, SlotStateTexture } from './gpu-buffers';

/** The marks of one style on the GPU. */
export interface MarkLayerBuffers {
  readonly style: MarkStyle;
  readonly segments: SegmentBuffer;
}

/**
 * The marks on the GPU. Invariant: the layers hold the marks last uploaded, one per style; the state of slot 0, the
 * only slot, is no emphasis.
 */
export class MarkBuffers {
  private current: readonly MarkLayerBuffers[] = [];
  readonly states: SlotStateTexture;

  constructor(private readonly gl: WebGL2RenderingContext) {
    this.states = new SlotStateTexture(gl);
  }

  /** The styles with their segments, in their order. */
  get layers(): readonly MarkLayerBuffers[] {
    return this.current;
  }

  /**
   * Replaces the marks.
   *
   * # Cost
   * One upload of the segments of each style; the buffers of the marks before are released.
   */
  upload(geometry: MarkGeometry): void {
    this.releaseLayers();
    this.current = geometry.layers.map((layer) => {
      const segments = new SegmentBuffer(this.gl);
      segments.upload(layer.segments, layer.segmentCount);
      return { style: layer.style, segments };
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
    this.current = [];
  }
}
