package org.ngengine.box3d4j;

@FunctionalInterface
public interface b3DrawTransformFcn {
    void invoke(b3WorldTransform transform, Object context);
}
