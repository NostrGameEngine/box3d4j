package org.ngengine.box3d4j;

/**
 * Releases a renderer-owned debug shape.
 */
@FunctionalInterface
public interface b3DestroyDebugShapeCallback {
    void invoke(Object userShape, Object userContext);
}
