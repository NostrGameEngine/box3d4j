package org.ngengine.box3d4j;

/**
 * Opaque joint handle.
 */
public class b3JointId {
    public int index1;
    public int world0;
    public int generation;

    public b3JointId() {
    }

    public b3JointId(int index1, int world0, int generation) {
        this.index1 = index1;
        this.world0 = world0 & 0xFFFF;
        this.generation = generation & 0xFFFF;
    }
}
