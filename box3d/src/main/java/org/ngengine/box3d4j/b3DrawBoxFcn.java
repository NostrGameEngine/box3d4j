package org.ngengine.box3d4j;

@FunctionalInterface
public interface b3DrawBoxFcn {
    void invoke(b3Vec3 extents, b3WorldTransform transform, int color, Object context);
}
