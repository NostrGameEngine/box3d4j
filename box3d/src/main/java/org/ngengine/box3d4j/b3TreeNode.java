package org.ngengine.box3d4j;

/**
 * Paired node in a dynamic AABB tree or a compact geometry tree.
 */
public class b3TreeNode {
    public int flagIndex;
    public int shapeIndex;
    public b3AABB aabb = new b3AABB();
    public long categoryBits;
    public b3TreeNodeChildren children = new b3TreeNodeChildren();
    public int child1;
    public int child2;
    public long userData;
    /**
     * Raw bytes of the child/user-data union retained while this node is free.
     */
    long unionData;
    public int parent;
    public int next;
    public int height;
    public int flags;

    public b3TreeNode() {
    }

    b3TreeNode(b3AABB bounds, int flagIndex, int value) {
        this.aabb = bounds;
        this.flagIndex = flagIndex;
        setRawValue(value);
    }

    boolean leaf() {
        return (flagIndex & B3PairedTree.LEAF) != 0;
    }

    int index() {
        return flagIndex & B3PairedTree.INDEX_MASK;
    }

    int height() {
        return leaf() ? 0 : height;
    }

    int rawValue() {
        return leaf() ? shapeIndex : height;
    }

    void setRawValue(int value) {
        if (leaf()) {
            shapeIndex = value;
            height = 0;
        } else {
            height = value;
            shapeIndex = 0;
        }
    }

    void copyFrom(b3TreeNode source) {
        setBounds(source.aabb);
        flagIndex = source.flagIndex;
        setRawValue(source.rawValue());
    }

    void setBounds(b3AABB source) {
        aabb.lowerBound.set(source.lowerBound.x, source.lowerBound.y, source.lowerBound.z);
        aabb.upperBound.set(source.upperBound.x, source.upperBound.y, source.upperBound.z);
    }

    public boolean isLeaf() {
        return flagIndex == 0 ? (flags & B3.b3_leafNode) != 0 : leaf();
    }

    public boolean isAllocated() {
        return flagIndex == 0 ? (flags & B3.b3_allocatedNode) != 0 : flagIndex != B3PairedTree.EMPTY;
    }

    void setChildren(int value1, int value2) {
        child1 = value1;
        child2 = value2;
        children.child1 = value1;
        children.child2 = value2;
    }

    void setChild1(int value) {
        child1 = value;
        children.child1 = value;
    }

    void setChild2(int value) {
        child2 = value;
        children.child2 = value;
    }
}
