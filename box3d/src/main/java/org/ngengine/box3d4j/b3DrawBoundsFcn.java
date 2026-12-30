package org.ngengine.box3d4j;

@FunctionalInterface
public interface b3DrawBoundsFcn {
    void invoke(b3AABB bounds, int color, Object context);
}
