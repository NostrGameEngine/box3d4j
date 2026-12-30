package org.ngengine.box3d4j;

/**
 * Dynamic binary AABB tree with separate paired-node and proxy storage.
 */
public class b3DynamicTree {
    public long version;
    public int[] parents;
    public int nodeEnd;
    public int pairFreeList;
    public b3TreeProxy[] proxies;
    public int proxyCapacity;
    public int proxyFreeList;
    public b3TreeNode[] swapNodes;
    public b3TreeNode[] leafNodes;
    public boolean dfsOrdered;
    B3PairedTree.Storage workspace;
    public b3TreeNode[] nodes = new b3TreeNode[0];
    public int root;
    public int nodeCount;
    public int nodeCapacity;
    public int proxyCount;
    public int freeList;
    public int[] leafIndices;
    public b3AABB[] leafBoxes;
    public b3Vec3[] leafCenters;
    public int[] binIndices;
    public int rebuildCapacity;
}
