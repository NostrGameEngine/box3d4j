package org.ngengine.box3d4j;

@FunctionalInterface
public interface b3CastResultFcn {
    float invoke(b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, long userMaterialId,
            int triangleIndex, int childIndex, Object context);
}
