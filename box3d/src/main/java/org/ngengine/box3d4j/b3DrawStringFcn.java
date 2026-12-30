package org.ngengine.box3d4j;

@FunctionalInterface
public interface b3DrawStringFcn {
    void invoke(b3Pos point, String text, int color, Object context);
}
