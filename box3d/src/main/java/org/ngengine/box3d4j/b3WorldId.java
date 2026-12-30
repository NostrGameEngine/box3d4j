package org.ngengine.box3d4j;

/**
 * Opaque world handle. Integer fields model upstream unsigned 16-bit values.
 */
public class b3WorldId {
    public int index1;
    public int generation;

    public b3WorldId() {
    }

    public b3WorldId(int index1, int generation) {
        this.index1 = index1 & 0xFFFF;
        this.generation = generation & 0xFFFF;
    }
}
