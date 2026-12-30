package org.ngengine.box3d4j;

/**
 * A spatial query recorded during the most recently replayed frame.
 */
public class b3RecQueryInfo {
    public int type;
    public b3QueryFilter filter = new b3QueryFilter();
    public b3AABB aabb = new b3AABB();
    public b3Pos origin = new b3Pos();
    public b3Vec3 translation = new b3Vec3();
    public int hitCount;
    public long key;
    public long id;
    public String name;
}
