package org.ngengine.box3d4j;

/**
 * Continuous collision result and diagnostic iteration counts.
 */
public class b3TOIOutput {
    public int state;
    public b3Vec3 point = new b3Vec3();
    public b3Vec3 normal = new b3Vec3();
    public float fraction;
    public float distance;
    public int distanceIterations;
    public int pushBackIterations;
    public int rootIterations;
    public boolean usedFallback;
}
