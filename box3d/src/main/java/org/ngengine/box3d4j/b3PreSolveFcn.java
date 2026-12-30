package org.ngengine.box3d4j;

/**
 * Optional contact callback that may disable a touching manifold for the current step.
 */
@FunctionalInterface
public interface b3PreSolveFcn {
    boolean invoke(b3ShapeId shapeIdA, b3ShapeId shapeIdB, b3Pos point, b3Vec3 normal, Object context);
}
