package org.ngengine.box3d4j;

/**
 * Simulation-size and solver counters for a world.
 */
public class b3Counters {
    public int bodyCount;
    public int shapeCount;
    public int contactCount;
    public int jointCount;
    public int islandCount;
    public int stackUsed;
    public int arenaCapacity;
    public int staticTreeHeight;
    public int treeHeight;
    public int satCallCount;
    public int satCacheHitCount;
    public int taskCount;
    public int enqueueCount;
    public long byteCount;
    public int[] colorCounts = new int[24];
    public int[] manifoldCounts = new int[17];
    public int awakeContactCount;
    public int recycledContactCount;
    public int distanceIterations;
    public int pushBackIterations;
    public int rootIterations;
}
