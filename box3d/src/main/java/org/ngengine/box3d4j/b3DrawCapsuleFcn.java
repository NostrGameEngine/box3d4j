package org.ngengine.box3d4j;

@FunctionalInterface
public interface b3DrawCapsuleFcn {
    void invoke(b3Pos p1, b3Pos p2, float radius, int color, float alpha, Object context);
}
