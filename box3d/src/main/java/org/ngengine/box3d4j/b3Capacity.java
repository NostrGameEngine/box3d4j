package org.ngengine.box3d4j;

/**
 * Optional initial capacities for world-owned data structures.
 */
public class b3Capacity {
    public int staticShapeCount;
    public int dynamicShapeCount;
    public int staticBodyCount;
    public int dynamicBodyCount;
    public int contactCount;

    public b3Capacity copy() {
        b3Capacity result = new b3Capacity();
        result.staticShapeCount = staticShapeCount;
        result.dynamicShapeCount = dynamicShapeCount;
        result.staticBodyCount = staticBodyCount;
        result.dynamicBodyCount = dynamicBodyCount;
        result.contactCount = contactCount;
        return result;
    }
}
