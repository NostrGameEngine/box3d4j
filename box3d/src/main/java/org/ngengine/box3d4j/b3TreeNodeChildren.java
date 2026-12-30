package org.ngengine.box3d4j;

/**
 * Child indices from the internal-node arm of Box3D's tree-node union.
 */
public class b3TreeNodeChildren {
    public int child1;
    public int child2;

    public b3TreeNodeChildren() {
    }

    public b3TreeNodeChildren(int child1, int child2) {
        this.child1 = child1;
        this.child2 = child2;
    }
}
