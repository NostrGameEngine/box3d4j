package org.ngengine.box3d4j;

/**
 * Opaque contact handle.
 */
public class b3ContactId {
    public int index1;
    public int world0;
    public int padding;
    public long generation;

    public b3ContactId() {
    }

    public b3ContactId(int index1, int world0, long generation) {
        this.index1 = index1;
        this.world0 = world0 & 0xFFFF;
        this.generation = generation & 0xFFFF_FFFFL;
    }
}
