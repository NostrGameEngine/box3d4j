package org.ngengine.box3d4j;

@FunctionalInterface
public interface b3DrawSegmentFcn {
    void invoke(b3Pos p1, b3Pos p2, int color, Object context);
}
