// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.B3_NULL_INDEX;
import static org.ngengine.box3d4j.B3.B3_PARALLEL_EDGE_TOL;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3_edgePairAxis;
import static org.ngengine.box3d4j.B3.b3_faceAxisA;
import static org.ngengine.box3d4j.B3.b3_faceAxisB;
import static org.ngengine.box3d4j.B3.b3_invalidAxis;

/**
 * Hull separating axes with inscribed-sphere culling and deterministic support indices.
 */
final class B3HullSAT {
    static final class Axis {
        final b3Vec3 normal = new b3Vec3();
        float separation;
        int indexA;
        int indexB;
        int type;

        void reset(int feature) {
            normal.set(0, 0, 0);
            separation = Float.NEGATIVE_INFINITY;
            indexA = indexB = B3_NULL_INDEX;
            type = feature;
        }
    }

    static final class Query {
        final Axis faceA = new Axis();
        final Axis faceB = new Axis();
        final Axis edge = new Axis();
        int separatedFeature;

        void reset() {
            faceA.reset(b3_faceAxisA);
            faceB.reset(b3_faceAxisB);
            edge.reset(b3_edgePairAxis);
            separatedFeature = b3_invalidAxis;
        }
    }

    private static final ThreadLocal<Workspace> WORKSPACE = ThreadLocal.withInitial(Workspace::new);

    private B3HullSAT() {
    }

    static void compute(Query result, b3HullData a, b3HullData b, b3Transform transform,
            boolean earlyReturn) {
        Workspace w = WORKSPACE.get();
        result.reset();
        matrix(w.rotation, transform.q);
        b3Matrix3 r = w.rotation;
        b3Matrix3 invR = w.inverse;
        invR.cx.set(r.cx.x, r.cy.x, r.cz.x);
        invR.cy.set(r.cx.y, r.cy.y, r.cz.y);
        invR.cz.set(r.cx.z, r.cy.z, r.cz.z);
        fillVertices(a, w.ax, w.ay, w.az);
        fillVertices(b, w.bx, w.by, w.bz);
        centerAndExtents(a.aabb, w.centerA, w.extentA);
        centerAndExtents(b.aabb, w.centerB, w.extentB);
        multiply(w.deltaCenter, r, b.center);
        w.deltaCenter.set((w.deltaCenter.x + transform.p.x) - a.center.x,
                (w.deltaCenter.y + transform.p.y) - a.center.y,
                (w.deltaCenter.z + transform.p.z) - a.center.z);
        float centerDistance = b3Length(w.deltaCenter);
        float radius = a.innerRadius + b.innerRadius;
        float radiusBound = radius - (B3_LINEAR_SLOP() + .001f * (centerDistance + radius));
        faceDots(a, w.deltaCenter, w.dotA, false);
        int seedA = largest(w.dotA, a.faceCount);
        int seedVertexB = 0;
        float floorA = Float.NEGATIVE_INFINITY;
        float seedSeparationA = Float.NEGATIVE_INFINITY;
        if (earlyReturn) {
            b3Plane plane = a.planes[seedA];
            negativeMultiply(w.direction, invR, plane.normal);
            seedSeparationA = separation(w, w.direction, b3Dot(plane.normal, transform.p) - plane.offset,
                    w.bx, w.by, w.bz, b.vertexCount, w.centerB, w.extentB);
            seedVertexB = w.supportIndex;
            floorA = b3MinFloat(seedSeparationA, (4.0f * B3_LINEAR_SLOP()));
        }
        for (int i = 0; i < a.faceCount; i++) {
            if (w.dotA[i] - radiusBound < b3MaxFloat(floorA, result.faceA.separation)) {
                continue;
            }
            b3Plane plane = a.planes[i];
            int vertex = seedVertexB;
            float value = seedSeparationA;
            if (!earlyReturn || i != seedA) {
                negativeMultiply(w.direction, invR, plane.normal);
                value = separation(w, w.direction, b3Dot(plane.normal, transform.p) - plane.offset,
                        w.bx, w.by, w.bz, b.vertexCount, w.centerB, w.extentB);
                vertex = w.supportIndex;
            }
            if (value > result.faceA.separation) {
                set(result.faceA, plane.normal, value, i, vertex);
                if (earlyReturn && value > (4.0f * B3_LINEAR_SLOP())) {
                    result.separatedFeature = b3_faceAxisA;
                    return;
                }
            }
        }
        negativeMultiply(w.temporary, invR, w.deltaCenter);
        faceDots(b, w.temporary, w.dotB, false);
        int seedB = largest(w.dotB, b.faceCount);
        int seedVertexA = 0;
        float floorB = Float.NEGATIVE_INFINITY;
        float seedSeparationB = Float.NEGATIVE_INFINITY;
        if (earlyReturn) {
            b3Plane plane = b.planes[seedB];
            negativeMultiply(w.direction, r, plane.normal);
            seedSeparationB = separation(w, w.direction, b3Dot(w.direction, transform.p) - plane.offset,
                    w.ax, w.ay, w.az, a.vertexCount, w.centerA, w.extentA);
            seedVertexA = w.supportIndex;
            floorB = b3MinFloat(b3MaxFloat(seedSeparationB, result.faceA.separation),
                    (4.0f * B3_LINEAR_SLOP()));
        }
        for (int i = 0; i < b.faceCount; i++) {
            if (w.dotB[i] - radiusBound < b3MaxFloat(floorB, result.faceB.separation)) {
                continue;
            }
            b3Plane plane = b.planes[i];
            negativeMultiply(w.direction, r, plane.normal);
            int vertex = seedVertexA;
            float value = seedSeparationB;
            if (!earlyReturn || i != seedB) {
                value = separation(w, w.direction, b3Dot(w.direction, transform.p) - plane.offset,
                        w.ax, w.ay, w.az, a.vertexCount, w.centerA, w.extentA);
                vertex = w.supportIndex;
            }
            if (value > result.faceB.separation) {
                set(result.faceB, w.direction, value, vertex, i);
                if (earlyReturn && value > (4.0f * B3_LINEAR_SLOP())) {
                    result.separatedFeature = b3_faceAxisB;
                    return;
                }
            }
        }
        float maxFace = b3MaxFloat(result.faceA.separation, result.faceB.separation);
        float slack = radius - radiusBound;
        float thresholdA = earlyReturn ? maxFace + b.innerRadius - slack : Float.NEGATIVE_INFINITY;
        float thresholdB = earlyReturn ? maxFace + a.innerRadius - slack : Float.NEGATIVE_INFINITY;
        multiply(w.temporary, r, b.center);
        w.temporary.set(w.temporary.x + transform.p.x, w.temporary.y + transform.p.y,
                w.temporary.z + transform.p.z);
        faceDots(a, w.temporary, w.planeA, true);
        w.temporary.set(a.center.x - transform.p.x, a.center.y - transform.p.y, a.center.z - transform.p.z);
        multiply(w.direction, invR, w.temporary);
        faceDots(b, w.direction, w.planeB, true);
        int countA = filter(a, w.planeA, thresholdA, w.edgesA, -1);
        int countB = filter(b, w.planeB, thresholdB, w.edgesB, -1);
        if (earlyReturn && countB * ((countA + 3) >> 2) >= 10) {
            float bound = maxFace - (.1f * B3_LINEAR_SLOP() + .001f * b3AbsFloat(centerDistance + radius));
            int vertexB = result.faceA.indexB != B3_NULL_INDEX ? result.faceA.indexB : seedVertexB;
            w.temporary.set(w.bx[vertexB], w.by[vertexB], w.bz[vertexB]);
            multiply(w.direction, r, w.temporary);
            w.direction.set(w.direction.x + transform.p.x, w.direction.y + transform.p.y,
                    w.direction.z + transform.p.z);
            faceDots(a, w.direction, w.planeA, true);
            countA = filter(a, w.planeA, bound, w.edgesA, countA);
            int vertexA = result.faceB.indexA != B3_NULL_INDEX ? result.faceB.indexA : seedVertexA;
            w.temporary.set(w.ax[vertexA] - transform.p.x, w.ay[vertexA] - transform.p.y,
                    w.az[vertexA] - transform.p.z);
            multiply(w.direction, invR, w.temporary);
            faceDots(b, w.direction, w.planeB, true);
            countB = filter(b, w.planeB, bound, w.edgesB, countB);
        }
        if (countA == 0 || countB == 0) {
            return;
        }
        for (int i = 0; i < b.vertexCount; i++) {
            w.temporary.set(w.bx[i], w.by[i], w.bz[i]);
            multiply(w.direction, r, w.temporary);
            w.transformedX[i] = -(w.direction.x + transform.p.x);
            w.transformedY[i] = -(w.direction.y + transform.p.y);
            w.transformedZ[i] = -(w.direction.z + transform.p.z);
        }
        for (int i = 0; i < b.faceCount; i++) {
            negativeMultiply(w.direction, r, b.planes[i].normal);
            w.normalX[i] = w.direction.x;
            w.normalY[i] = w.direction.y;
            w.normalZ[i] = w.direction.z;
        }
        float squaredTolerance = B3_PARALLEL_EDGE_TOL * B3_PARALLEL_EDGE_TOL;
        for (int i = 0; i < countA; i++) {
            int edge = w.edgesA[i];
            int v0 = a.edges[edge].origin;
            int v1 = a.edges[edge + 1].origin;
            w.dx[i] = w.ax[v1] - w.ax[v0];
            w.dy[i] = w.ay[v1] - w.ay[v0];
            w.dz[i] = w.az[v1] - w.az[v0];
            w.tolerance[i] = squaredTolerance * (w.dx[i] * w.dx[i] + w.dy[i] * w.dy[i] + w.dz[i] * w.dz[i]);
        }
        float epsilon = -B3_LINEAR_SLOP() * B3_LINEAR_SLOP();
        for (int j = 0; j < countB; j++) {
            int edgeB = w.edgesB[j];
            int f0 = b.edges[edgeB].face;
            int f1 = b.edges[edgeB + 1].face;
            int v0 = b.edges[edgeB].origin;
            int v1 = b.edges[edgeB + 1].origin;
            float cx = w.normalX[f0];
            float cy = w.normalY[f0];
            float cz = w.normalZ[f0];
            float ex = w.normalX[f1];
            float ey = w.normalY[f1];
            float ez = w.normalZ[f1];
            float dcx = w.transformedX[v1] - w.transformedX[v0];
            float dcy = w.transformedY[v1] - w.transformedY[v0];
            float dcz = w.transformedZ[v1] - w.transformedZ[v0];
            for (int i = 0; i < countA; i++) {
                float cba = cx * w.dx[i] + cy * w.dy[i] + cz * w.dz[i];
                float dba = ex * w.dx[i] + ey * w.dy[i] + ez * w.dz[i];
                if (cba * dba >= epsilon) {
                    continue;
                }
                int edgeA = w.edgesA[i];
                b3Vec3 n0 = a.planes[a.edges[edgeA].face].normal;
                b3Vec3 n1 = a.planes[a.edges[edgeA + 1].face].normal;
                float adc = n0.x * dcx + n0.y * dcy + n0.z * dcz;
                float bdc = n1.x * dcx + n1.y * dcy + n1.z * dcz;
                if (adc * bdc >= epsilon || cba * bdc >= epsilon) {
                    continue;
                }
                if (b3MaxFloat(cba * cba, dba * dba) <= w.tolerance[i]) {
                    continue;
                }
                float t = -cba / (dba - cba);
                float nx = cx + t * (ex - cx);
                float ny = cy + t * (ey - cy);
                float nz = cz + t * (ez - cz);
                float inverse = 1f / (float) Math.sqrt(nx * nx + ny * ny + nz * nz);
                nx = inverse * nx;
                ny = inverse * ny;
                nz = inverse * nz;
                int av0 = a.edges[edgeA].origin;
                float value = -((w.ax[av0] + w.transformedX[v0]) * nx
                        + (w.ay[av0] + w.transformedY[v0]) * ny + (w.az[av0] + w.transformedZ[v0]) * nz);
                if (value > result.edge.separation) {
                    result.edge.normal.set(nx, ny, nz);
                    result.edge.separation = value;
                    result.edge.indexA = edgeA;
                    result.edge.indexB = edgeB;
                    if (earlyReturn && value > (4.0f * B3_LINEAR_SLOP())) {
                        result.separatedFeature = b3_edgePairAxis;
                        return;
                    }
                }
            }
        }
    }

    private static void set(Axis axis, b3Vec3 normal, float separation, int a, int b) {
        axis.normal.set(normal);
        axis.separation = separation;
        axis.indexA = a;
        axis.indexB = b;
    }

    private static int filter(b3HullData hull, float[] planes, float bound, int[] indices, int count) {
        boolean initial = count < 0;
        if (initial) {
            count = hull.edgeCount / 2;
        }
        int kept = 0;
        for (int k = 0; k < count; k++) {
            int index = initial ? 2 * k : indices[k];
            int f0 = hull.edges[index].face;
            int f1 = hull.edges[index + 1].face;
            float cosine = hull.edgeCosines.length > index / 2 ? hull.edgeCosines[index / 2]
                    : b3Dot(hull.planes[f0].normal, hull.planes[f1].normal);
            indices[kept] = index;
            if (candidate(planes[f0], planes[f1], cosine, bound)) {
                kept++;
            }
        }
        return kept;
    }

    static boolean candidate(float a1, float a2, float cosine, float bound) {
        float hi = b3MaxFloat(a1, a2);
        float lo = b3MinFloat(a1, a2);
        float u = lo - cosine * hi;
        float s = 1f - cosine * cosine;
        float lhs = u * u;
        float rhs = ((bound - hi) * (bound + hi)) * s;
        return hi >= bound | (u >= 0f & (lhs >= rhs | s < 1e-4f));
    }

    private static float separation(Workspace w, b3Vec3 direction, float plane, float[] x, float[] y,
            float[] z,
            int count, b3Vec3 center, b3Vec3 extent) {
        float bias = b3Dot(direction, center) + 1.0625f * (b3AbsFloat(direction.x) * extent.x
                + b3AbsFloat(direction.y) * extent.y + b3AbsFloat(direction.z) * extent.z);
        float minimum = Float.POSITIVE_INFINITY;
        int wideCount = (count + 3) & ~3;
        for (int i = 0; i < wideCount; i++) {
            float dot = direction.x * x[i] + direction.y * y[i] + direction.z * z[i];
            int bits = (Float.floatToRawIntBits(bias - dot) & ~127) | i;
            float value = Float.intBitsToFloat(bits);
            if (value < minimum) {
                minimum = value;
            }
        }
        int vertex = Float.floatToRawIntBits(minimum) & 127;
        w.supportIndex = vertex;
        return plane - (direction.x * x[vertex] + direction.y * y[vertex] + direction.z * z[vertex]);
    }

    private static void fillVertices(b3HullData hull, float[] x, float[] y, float[] z) {
        int count = (hull.vertexCount + 7) & ~7;
        for (int i = 0; i < count; i++) {
            b3Vec3 p = hull.points[i < hull.vertexCount ? i : 0];
            x[i] = p.x;
            y[i] = p.y;
            z[i] = p.z;
        }
    }

    private static int largest(float[] values, int count) {
        int result = 0;
        for (int i = 1; i < count; i++) {
            if (values[i] > values[result]) {
                result = i;
            }
        }
        return result;
    }

    private static void faceDots(b3HullData hull, b3Vec3 direction, float[] out, boolean subtractOffset) {
        for (int i = 0; i < hull.faceCount; i++) {
            out[i] = b3Dot(hull.planes[i].normal, direction);
            if (subtractOffset) {
                out[i] -= hull.planes[i].offset;
            }
        }
    }

    private static void centerAndExtents(b3AABB box, b3Vec3 center, b3Vec3 extent) {
        center.set(.5f * (box.lowerBound.x + box.upperBound.x), .5f * (box.lowerBound.y + box.upperBound.y),
                .5f * (box.lowerBound.z + box.upperBound.z));
        extent.set(.5f * (box.upperBound.x - box.lowerBound.x), .5f * (box.upperBound.y - box.lowerBound.y),
                .5f * (box.upperBound.z - box.lowerBound.z));
    }

    private static void negativeMultiply(b3Vec3 out, b3Matrix3 matrix, b3Vec3 vector) {
        multiply(out, matrix, vector);
        out.set(-out.x, -out.y, -out.z);
    }

    private static void multiply(b3Vec3 out, b3Matrix3 m, b3Vec3 v) {
        out.set(m.cx.x * v.x + m.cy.x * v.y + m.cz.x * v.z,
                m.cx.y * v.x + m.cy.y * v.y + m.cz.y * v.z,
                m.cx.z * v.x + m.cy.z * v.y + m.cz.z * v.z);
    }

    private static void matrix(b3Matrix3 out, b3Quat q) {
        float xx = q.v.x * q.v.x;
        float yy = q.v.y * q.v.y;
        float zz = q.v.z * q.v.z;
        float xy = q.v.x * q.v.y;
        float xz = q.v.x * q.v.z;
        float xw = q.v.x * q.s;
        float yz = q.v.y * q.v.z;
        float yw = q.v.y * q.s;
        float zw = q.v.z * q.s;
        out.cx.set(1f - 2f * (yy + zz), 2f * (xy + zw), 2f * (xz - yw));
        out.cy.set(2f * (xy - zw), 1f - 2f * (xx + zz), 2f * (yz + xw));
        out.cz.set(2f * (xz + yw), 2f * (yz - xw), 1f - 2f * (xx + yy));
    }

    private static final class Workspace {
        final b3Matrix3 rotation = new b3Matrix3();
        final b3Matrix3 inverse = new b3Matrix3();
        final b3Vec3 centerA = new b3Vec3();
        final b3Vec3 centerB = new b3Vec3();
        final b3Vec3 extentA = new b3Vec3();
        final b3Vec3 extentB = new b3Vec3();
        final b3Vec3 deltaCenter = new b3Vec3();
        final b3Vec3 direction = new b3Vec3();
        final b3Vec3 temporary = new b3Vec3();
        final float[] ax = new float[136];
        final float[] ay = new float[136];
        final float[] az = new float[136];
        final float[] bx = new float[136];
        final float[] by = new float[136];
        final float[] bz = new float[136];
        final float[] dotA = new float[136];
        final float[] dotB = new float[136];
        final float[] planeA = new float[136];
        final float[] planeB = new float[136];
        final float[] transformedX = new float[136];
        final float[] transformedY = new float[136];
        final float[] transformedZ = new float[136];
        final float[] normalX = new float[136];
        final float[] normalY = new float[136];
        final float[] normalZ = new float[136];
        final float[] dx = new float[136];
        final float[] dy = new float[136];
        final float[] dz = new float[136];
        final float[] tolerance = new float[136];
        final int[] edgesA = new int[136];
        final int[] edgesB = new int[136];
        int supportIndex;
    }
}
