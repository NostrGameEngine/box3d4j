package org.ngengine.box3d4j;

/**
 * Draws a renderer-owned shape handle.
 * The boolean return is retained for Java source compatibility and is ignored by the engine.
 */
@FunctionalInterface
public interface b3DrawShapeFcn {
    boolean invoke(Object userShape, b3WorldTransform transform, int color, Object context);
}
