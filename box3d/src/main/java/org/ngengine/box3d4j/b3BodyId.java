package org.ngengine.box3d4j;

/**
 * Opaque body handle.
 */
public class b3BodyId {
    public int index1;
    public int world0;
    public int generation;

    public b3BodyId() {
    }

    public b3BodyId(int index1, int world0, int generation) {
        this.index1 = index1;
        this.world0 = world0 & 0xFFFF;
        this.generation = generation & 0xFFFF;
    }
}
