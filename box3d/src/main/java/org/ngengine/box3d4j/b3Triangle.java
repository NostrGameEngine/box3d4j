package org.ngengine.box3d4j;

/**
 * Scaled mesh triangle plus original vertex indices and edge flags.
 */
public class b3Triangle {
    public b3Vec3[] vertices = b3Vec3.array(3);
    public int i1;
    public int i2;
    public int i3;
    public int flags;
}
