package org.ngengine.box3d4j;

/**
 * Deterministic cosine/sine pair. Mirrors Box3D's {@code b3CosSin}.
 */
public class b3CosSin {
    public float cosine;
    public float sine;

    public b3CosSin() {
    }

    public b3CosSin(float cosine, float sine) {
        this.cosine = cosine;
        this.sine = sine;
    }

    public b3CosSin(b3CosSin other) {
        this(other.cosine, other.sine);
    }

    public b3CosSin copy() {
        return new b3CosSin(this);
    }
}
