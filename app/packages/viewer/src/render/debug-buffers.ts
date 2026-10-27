// The GPU's copy of the debug values: per value its triangles, its line segments and its dots, drawn in the value's
// colour as its placement says, and one slot state for all of them (debug values have no emphasis).
import type { DebugPlacement, Vec3 } from '../api';
import type { DebugGeometry } from '../scene/debug-geometry';
import { SegmentBuffer, SlotStateTexture, VertexBuffer } from './gpu-buffers';
import { debugColor } from './palette';

/** One debug value on the GPU. */
export interface DebugLayerBuffers {
  readonly color: Vec3;
  readonly placement: DebugPlacement;
  readonly triangles: VertexBuffer;
  readonly lines: SegmentBuffer;
  readonly dots: SegmentBuffer;
}

/**
 * The debug values on the GPU. Invariant: the layers hold the geometry last uploaded, one per value; the state of
 * slot 0, the only slot, is no emphasis.
 *
 * A draw per value, in its colour from a uniform. Rejected: a colour per slot in the slot states, which hold an
 * emphasis code and a material index of a byte each and would need a third byte read by every program for a handful of
 * values.
 */
export class DebugBuffers {
  private current: readonly DebugLayerBuffers[] = [];
  readonly states: SlotStateTexture;

  constructor(private readonly gl: WebGL2RenderingContext) {
    this.states = new SlotStateTexture(gl);
  }

  /** The values, in their order. */
  get layers(): readonly DebugLayerBuffers[] {
    return this.current;
  }

  /**
   * Replaces the values.
   *
   * # Cost
   * One upload of the corner records, segments and dots of each value; the buffers of the values before are released.
   */
  upload(geometry: DebugGeometry): void {
    this.releaseLayers();
    this.current = geometry.layers.map((layer) => {
      const triangles = new VertexBuffer(this.gl, 'corners');
      triangles.upload(layer.corners, layer.cornerCount);
      const lines = new SegmentBuffer(this.gl);
      lines.upload(layer.segments, layer.segmentCount);
      const dots = new SegmentBuffer(this.gl);
      dots.upload(layer.dots, layer.dotCount);
      return { color: debugColor(layer.value), placement: layer.placement, triangles, lines, dots };
    });
  }

  /** Releases the GPU resources. */
  dispose(): void {
    this.releaseLayers();
    this.states.dispose();
  }

  private releaseLayers(): void {
    for (const layer of this.current) {
      layer.triangles.dispose();
      layer.lines.dispose();
      layer.dots.dispose();
    }
    this.current = [];
  }
}
