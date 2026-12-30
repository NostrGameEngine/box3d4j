package org.ngengine.box3d4j;

/**
 * Summary scanned from a recording when an incremental player is opened.
 */
public class b3RecPlayerInfo {
    public int frameCount;
    public int workerCount;
    public float timeStep;
    public int subStepCount;
    public float lengthScale;
    public b3AABB bounds = new b3AABB();
}
