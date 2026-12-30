package org.ngengine.box3d4j;

/**
 * Pair of incoming/outgoing contact features used for persistent contact IDs.
 */
public class b3FeaturePair {
    public int owner1;
    public int index1;
    public int owner2;
    public int index2;

    public b3FeaturePair() {
    }

    public b3FeaturePair(int owner1, int index1, int owner2, int index2) {
        this.owner1 = owner1;
        this.index1 = index1;
        this.owner2 = owner2;
        this.index2 = index2;
    }

    public b3FeaturePair(b3FeaturePair other) {
        this(other.owner1, other.index1, other.owner2, other.index2);
    }
}
