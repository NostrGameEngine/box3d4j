package org.ngengine.box3d4j;

import java.util.ArrayList;
import java.util.List;

/**
 * Three-tree broad phase with moved flags in paired nodes.
 */
public class b3BroadPhase {
    public b3DynamicTree[] trees = new b3DynamicTree[B3.b3_bodyTypeCount];
    public b3BitSet[] movedProxies = new b3BitSet[B3.b3_bodyTypeCount];
    public List<Integer> moveArray = new ArrayList<>();
    public Object moveResults;
    public Object movePairs;
    public int movePairCapacity;
    public int movePairIndex;
    public int[] movedSiblings;
    public b3HashSet pairSet;
}
