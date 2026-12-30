package org.ngengine.box3d4j;

@FunctionalInterface
public interface b3DrawPointFcn {
    void invoke(b3Pos point, float size, int color, Object context);
}
