package org.box3d4j;

/** Simulation-size and solver counters for a world. */
public class b3Counters {
    public int bodyCount,shapeCount,contactCount,jointCount,islandCount;
    public int stackUsed,arenaCapacity,staticTreeHeight,treeHeight,satCallCount,satCacheHitCount,taskCount;
    public long byteCount;
    public int[] colorCounts=new int[24];
    public int[] manifoldCounts=new int[17];
    public int awakeContactCount,recycledContactCount,distanceIterations,pushBackIterations,rootIterations;
}
