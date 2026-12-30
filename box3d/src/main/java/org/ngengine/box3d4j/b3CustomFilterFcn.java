package org.ngengine.box3d4j;

/**
 * Optional broad-phase pair filter invoked for shapes that enable custom filtering.
 */
@FunctionalInterface
public interface b3CustomFilterFcn {
    boolean invoke(b3ShapeId shapeIdA, b3ShapeId shapeIdB, Object context);
}
