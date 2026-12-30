package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Shape_GetUserData;

import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Callback state shared by the direct collision-query sample ports.
 */
final class CollisionCastSupport {
    private CollisionCastSupport() {
    }

    static final class Context {
        final b3Pos[] points = { new b3Pos(), new b3Pos(), new b3Pos() };
        final b3Vec3[] normals = { new b3Vec3(), new b3Vec3(), new b3Vec3() };
        final float[] fractions = { Float.MAX_VALUE, Float.MAX_VALUE, Float.MAX_VALUE };
        final long[] materialIds = new long[3];
        final int[] triangleIndices = new int[3];
        final int[] childIndices = new int[3];
        int count;
        boolean initialOverlap;
    }

    static float closest(b3ShapeId shapeId, b3Pos point, b3Vec3 normal,
            float fraction, long materialId, int triangleIndex,
            int childIndex, Object value) {
        Context context = (Context) value;
        if (!context.initialOverlap && fraction == 0.0f) {
            return -1.0f;
        }
        Object userData = b3Shape_GetUserData(shapeId);
        if (userData instanceof Number && ((Number) userData).intValue() == 1) {
            return -1.0f;
        }
        set(context, 0, point, normal, fraction, materialId, triangleIndex, childIndex);
        context.count = 1;
        return fraction;
    }

    static float any(b3ShapeId shapeId, b3Pos point, b3Vec3 normal,
            float fraction, long materialId, int triangleIndex,
            int childIndex, Object value) {
        Context context = (Context) value;
        if (!context.initialOverlap && fraction == 0.0f) {
            return -1.0f;
        }
        Object userData = b3Shape_GetUserData(shapeId);
        if (userData instanceof Number && ((Number) userData).intValue() == 1) {
            return -1.0f;
        }
        set(context, 0, point, normal, fraction, materialId, triangleIndex, childIndex);
        context.count = 1;
        return 0.0f;
    }

    static float multiple(b3ShapeId shapeId, b3Pos point, b3Vec3 normal,
            float fraction, long materialId, int triangleIndex,
            int childIndex, Object value) {
        Context context = (Context) value;
        if (!context.initialOverlap && fraction == 0.0f) {
            return -1.0f;
        }
        Object userData = b3Shape_GetUserData(shapeId);
        if (userData instanceof Number && ((Number) userData).intValue() == 1) {
            return -1.0f;
        }
        if (context.count >= 3) {
            return 0.0f;
        }
        set(context, context.count, point, normal, fraction, materialId, triangleIndex,
                childIndex);
        ++context.count;
        return context.count == 3 ? 0.0f : 1.0f;
    }

    static float sorted(b3ShapeId shapeId, b3Pos point, b3Vec3 normal,
            float fraction, long materialId, int triangleIndex,
            int childIndex, Object value) {
        Context context = (Context) value;
        if (!context.initialOverlap && fraction == 0.0f) {
            return -1.0f;
        }
        Object userData = b3Shape_GetUserData(shapeId);
        if (userData instanceof Number && ((Number) userData).intValue() == 1) {
            return -1.0f;
        }
        int index = context.count;
        while (index > 0 && fraction < context.fractions[index - 1]) {
            --index;
        }
        if (context.count == 3 && index == 3) {
            return context.fractions[2];
        }
        int last = Math.min(2, context.count);
        for (int i = last; i > index; --i) {
            copy(context, i - 1, i);
        }
        set(context, index, point, normal, fraction, materialId, triangleIndex, childIndex);
        context.count = Math.min(3, context.count + 1);
        return context.count == 3 ? context.fractions[2] : 1.0f;
    }

    private static void set(Context context, int index, b3Pos point, b3Vec3 normal,
            float fraction, long materialId, int triangleIndex,
            int childIndex) {
        context.points[index] = new b3Pos(point);
        context.normals[index] = normal.copy();
        context.fractions[index] = fraction;
        context.materialIds[index] = materialId;
        context.triangleIndices[index] = triangleIndex;
        context.childIndices[index] = childIndex;
    }

    private static void copy(Context context, int from, int to) {
        context.points[to] = new b3Pos(context.points[from]);
        context.normals[to] = context.normals[from].copy();
        context.fractions[to] = context.fractions[from];
        context.materialIds[to] = context.materialIds[from];
        context.triangleIndices[to] = context.triangleIndices[from];
        context.childIndices[to] = context.childIndices[from];
    }
}
