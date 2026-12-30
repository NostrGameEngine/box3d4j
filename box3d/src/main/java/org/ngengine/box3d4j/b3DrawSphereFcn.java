package org.ngengine.box3d4j;

@FunctionalInterface
public interface b3DrawSphereFcn {
    void invoke(b3Pos center, float radius, int color, float alpha, Object context);
}
