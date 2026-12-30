package org.ngengine.box3d4j;

/**
 * Creates a renderer-owned representation of a Box3D debug shape.
 */
@FunctionalInterface
public interface b3CreateDebugShapeCallback {
    Object invoke(b3DebugShape debugShape, Object userContext);
}
