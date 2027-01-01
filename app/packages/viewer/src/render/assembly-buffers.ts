// The GPU's copy of an assembly (see `layOutAssembly`): per unit its faces, edges and sides of triangles, uploaded once
// and drawn once per instance from its instance records, and one table of slot states for all units, so that a frame
// draws the assembly as it draws a view.
import { EMPHASIS_NONE } from '../emphasis';
import type { AssemblyLayout, AssemblyUnit } from '../scene/assembly-scene';
import { SLOT_STATE_COMPONENTS } from '../scene/view-geometry';
import { assembleTriangleSides } from '../scene/view-geometry';
import {
  FloatTableTexture,
  InstanceBuffer,
  SegmentBuffer,
  type SegmentSource,
  SlotStateTexture,
  type TriangleSource,
  VertexBuffer,
} from './gpu-buffers';
import { THREAD_RECORD_TEXELS } from './shaders/common';
import type { DrawnView } from './view-buffers';

/**
 * The buffers of one unit. Invariant: `faces` and `edges` hold the unit's geometry and `instances` the records of its
 * last layout; `sides` holds the sides of its triangles once `sidesUploaded`.
 */
class UnitBuffers {
  readonly instances: InstanceBuffer;
  readonly faces: VertexBuffer;
  readonly edges: SegmentBuffer;
  readonly sides: SegmentBuffer;
  sidesUploaded = false;

  constructor(
    gl: WebGL2RenderingContext,
    readonly unit: AssemblyUnit,
  ) {
    this.instances = new InstanceBuffer(gl);
    this.faces = new VertexBuffer(gl, 'corners', this.instances);
    this.edges = new SegmentBuffer(gl, 'plain', this.instances);
    this.sides = new SegmentBuffer(gl, 'plain', this.instances);
    const { geometry } = unit;
    this.faces.upload(geometry.corners, geometry.cornerCount);
    this.edges.upload(geometry.edgeSegments, geometry.edgeSegmentCount);
  }

  dispose(): void {
    this.faces.dispose();
    this.edges.dispose();
    this.sides.dispose();
    this.instances.dispose();
  }
}

/** A source that draws nothing: the assembly has no regions and no curves. */
const NO_TRIANGLES: TriangleSource = { count: 0, draw: () => undefined };
const NO_SEGMENTS: SegmentSource = { count: 0, draw: () => undefined };

/**
 * An assembly on the GPU. Invariant: the units drawn are those of the last layout, in its order, each with its
 * instance records; the slot states hold every unit's slots from its first slot in that layout. Its faces lie on no
 * thread: the relief of a thread is not drawn on placed bodies, so the thread table is empty.
 */
export class AssemblyBuffers implements DrawnView {
  readonly states: SlotStateTexture;
  readonly threads: FloatTableTexture;
  readonly values = null;
  readonly lattices = null;
  readonly regions = NO_TRIANGLES;
  readonly curves = NO_SEGMENTS;
  readonly faces: TriangleSource;
  readonly edges: SegmentSource;
  readonly triangleSides: SegmentSource;
  private units = new Map<AssemblyUnit, UnitBuffers>();
  private drawn: readonly UnitBuffers[] = [];
  /** The units and their first slots the states were written for, as one key; none before the first write. */
  private statesKey: readonly (AssemblyUnit | number)[] | null = null;
  private bodies = 0;

  constructor(private readonly gl: WebGL2RenderingContext) {
    this.states = new SlotStateTexture(gl);
    this.threads = new FloatTableTexture(gl, THREAD_RECORD_TEXELS);
    const drawn = (): readonly UnitBuffers[] => this.drawn;
    this.faces = {
      get count() {
        return drawn().reduce((sum, unit) => sum + unit.faces.count * unit.instances.count, 0);
      },
      draw: (mode) => {
        for (const unit of drawn()) unit.faces.draw(mode);
      },
    };
    this.edges = {
      get count() {
        return drawn().reduce((sum, unit) => sum + unit.edges.count * unit.instances.count, 0);
      },
      draw: () => {
        for (const unit of drawn()) unit.edges.draw();
      },
    };
    this.triangleSides = {
      get count() {
        return drawn().reduce(
          (sum, unit) => sum + (unit.sidesUploaded ? unit.sides.count * unit.instances.count : 0),
          0,
        );
      },
      draw: () => {
        for (const unit of drawn()) {
          if (unit.sidesUploaded) unit.sides.draw();
        }
      },
    };
  }

  /** The number of bodies drawn, one per instance. */
  get faceBodies(): number {
    return this.bodies;
  }

  /**
   * Takes a layout: the geometry of every unit new to it, the instance records of all, and the slot states where the
   * units or their first slots changed or `looksChanged` (with the rows of the looks of each unit's slots from
   * `rowsOf`). The buffers of units no longer laid out are released.
   *
   * # Cost
   * One upload of the corner records and edge segments of each new unit; one of the instance records per unit (64
   * bytes per instance); with the states written, O(s) for s slots of all units and one upload of them.
   */
  upload(layout: AssemblyLayout, rowsOf: (unit: AssemblyUnit) => Uint16Array, looksChanged: boolean): void {
    const units = new Map<AssemblyUnit, UnitBuffers>();
    for (const { placed, records } of layout.units) {
      const buffers = this.units.get(placed.unit) ?? new UnitBuffers(this.gl, placed.unit);
      buffers.instances.upload(records, placed.instances.length);
      units.set(placed.unit, buffers);
    }
    for (const [unit, buffers] of this.units) {
      if (!units.has(unit)) buffers.dispose();
    }
    this.units = units;
    this.drawn = [...units.values()];
    this.bodies = layout.instanceCount;
    const key = layout.units.flatMap(({ placed, slotBase }) => [placed.unit, slotBase]);
    if (looksChanged || this.statesKey === null || !sameKey(key, this.statesKey)) {
      this.states.write(layout.slotCount, (target) => {
        for (const { placed, slotBase } of layout.units) {
          const { slots } = placed.unit.geometry;
          const base = slotBase * SLOT_STATE_COMPONENTS;
          const own = target.subarray(base, base + slots.count * SLOT_STATE_COMPONENTS);
          slots.writeStates(own, () => EMPHASIS_NONE, rowsOf(placed.unit));
        }
      });
      this.statesKey = key;
    }
  }

  /**
   * Uploads the sides of the triangles of every unit drawn that has none uploaded yet (see `assembleTriangleSides`),
   * for a display style that draws them.
   *
   * # Cost
   * That of `assembleTriangleSides` and one upload per unit without them; nothing for the others.
   */
  uploadTriangleSides(): void {
    for (const unit of this.drawn) {
      if (!unit.sidesUploaded) {
        const sides = assembleTriangleSides(unit.unit.geometry);
        unit.sides.upload(sides.segments, sides.count);
        unit.sidesUploaded = true;
      }
    }
  }

  /** Releases the GPU resources. */
  dispose(): void {
    for (const buffers of this.units.values()) buffers.dispose();
    this.units.clear();
    this.drawn = [];
    this.states.dispose();
    this.threads.dispose();
  }
}

/** Whether two keys of the states' layout are the same, element by element. */
function sameKey(a: readonly (AssemblyUnit | number)[], b: readonly (AssemblyUnit | number)[]): boolean {
  return a.length === b.length && a.every((part, index) => part === b[index]);
}
