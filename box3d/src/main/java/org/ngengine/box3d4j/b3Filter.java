package org.ngengine.box3d4j;

/**
 * Shape collision filtering data.
 */
public class b3Filter {
    public long categoryBits;
    public long maskBits;
    public int groupIndex;

    public b3Filter copy() {
        b3Filter result = new b3Filter();
        result.categoryBits = categoryBits;
        result.maskBits = maskBits;
        result.groupIndex = groupIndex;
        return result;
    }
}
