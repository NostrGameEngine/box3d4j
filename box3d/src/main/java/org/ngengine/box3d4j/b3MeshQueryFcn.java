package org.ngengine.box3d4j;

/**
 * Callback for mesh triangles that may overlap a query AABB. Return false to stop traversal.
 */
@FunctionalInterface
public interface b3MeshQueryFcn {
    boolean invoke(b3Vec3 a, b3Vec3 b, b3Vec3 c, int triangleIndex, Object context);
}
