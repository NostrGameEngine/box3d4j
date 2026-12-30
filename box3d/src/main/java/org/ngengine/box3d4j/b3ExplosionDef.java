package org.ngengine.box3d4j;

/**
 * Explosion parameters. Initialize with {@link B3#b3DefaultExplosionDef()}.
 */
public class b3ExplosionDef {
    public long maskBits;
    public b3Pos position = new b3Pos();
    public float radius;
    public float falloff;
    public float impulsePerArea;
}
