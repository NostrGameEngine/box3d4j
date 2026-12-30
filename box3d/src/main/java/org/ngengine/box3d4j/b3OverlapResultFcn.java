package org.ngengine.box3d4j;

@FunctionalInterface
public interface b3OverlapResultFcn {
    boolean invoke(b3ShapeId shapeId, Object context);
}
