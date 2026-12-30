package org.ngengine.box3d4j;

/**
 * Opaque shape handle.
 */
public class b3ShapeId {
    public int index1;
    public int world0;
    public int generation;

    public b3ShapeId() {
    }

    public b3ShapeId(int index1, int world0, int generation) {
        this.index1 = index1;
        this.world0 = world0 & 0xFFFF;
        this.generation = generation & 0xFFFF;
    }
}
