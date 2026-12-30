package org.ngengine.box3d4j;

@FunctionalInterface
public interface b3PlaneResultFcn {
    boolean invoke(b3ShapeId shapeId, b3PlaneResult[] planes, int planeCount, Object context);
}
