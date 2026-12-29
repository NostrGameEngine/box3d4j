package org.box3d4j;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;

/**
 * The self-contained hull layout at upstream f36d061, including derived SAT data.
 */
final class B3HullFormat {
    static final long VERSION = 0x6b1e39d4a87c25f3L;
    static final int HEADER_BYTES = 152;

    private B3HullFormat() {
    }

    static void applyLayout(b3HullData hull) {
        hull.version = VERSION;
        hull.vertexOffset = HEADER_BYTES;
        hull.pointOffset = hull.vertexOffset + align8(hull.vertexCount);
        hull.edgeOffset = hull.pointOffset + align8(12 * hull.vertexCount);
        hull.planeOffset = hull.edgeOffset + align8(4 * hull.edgeCount);
        hull.faceOffset = hull.planeOffset + align8(16 * hull.faceCount);
        hull.soaVertexOffset = hull.faceOffset + align8(hull.faceCount);
        hull.soaNormalOffset = hull.soaVertexOffset + align8(12 * ((hull.vertexCount + 7) & ~7));
        hull.edgeCosineOffset = hull.soaNormalOffset + align8(12 * ((hull.faceCount + 7) & ~7));
        hull.byteCount = hull.edgeCosineOffset + align8(4 * (hull.edgeCount / 2));
    }

    static b3HullData read(byte[] source) {
        ByteBuffer bytes = B3GeometryBlob.open(source, VERSION, HEADER_BYTES, 144);
        b3HullData hull = new b3HullData();
        hull.version = VERSION;
        hull.hash = bytes.getLong(8);
        hull.aabb = B3GeometryBlob.bounds(bytes, 16);
        hull.surfaceArea = bytes.getFloat(40);
        hull.volume = bytes.getFloat(44);
        hull.innerRadius = bytes.getFloat(48);
        hull.center = B3GeometryBlob.vec(bytes, 52);
        hull.centralInertia = new b3Matrix3(B3GeometryBlob.vec(bytes, 64),
                B3GeometryBlob.vec(bytes, 76), B3GeometryBlob.vec(bytes, 88));
        hull.vertexCount = bytes.getInt(100);
        hull.vertexOffset = bytes.getInt(104);
        hull.pointOffset = bytes.getInt(108);
        hull.edgeCount = bytes.getInt(112);
        hull.edgeOffset = bytes.getInt(116);
        hull.faceCount = bytes.getInt(120);
        hull.planeOffset = bytes.getInt(124);
        hull.faceOffset = bytes.getInt(128);
        hull.soaVertexOffset = bytes.getInt(132);
        hull.soaNormalOffset = bytes.getInt(136);
        hull.edgeCosineOffset = bytes.getInt(140);
        hull.byteCount = bytes.getInt(144);
        hull.padding = bytes.getInt(148);
        if (hull.vertexCount < 4 || hull.vertexCount > 128 || hull.faceCount < 4 || hull.faceCount > 128
                || hull.edgeCount < 12 || hull.edgeCount > 256 || (hull.edgeCount & 1) != 0) {
            throw new IllegalArgumentException("hull exceeds the current native layout limits");
        }
        B3GeometryBlob.range(bytes, hull.vertexOffset, 1, hull.vertexCount, HEADER_BYTES);
        B3GeometryBlob.range(bytes, hull.pointOffset, 12, hull.vertexCount, HEADER_BYTES);
        B3GeometryBlob.range(bytes, hull.edgeOffset, 4, hull.edgeCount, HEADER_BYTES);
        B3GeometryBlob.range(bytes, hull.planeOffset, 16, hull.faceCount, HEADER_BYTES);
        B3GeometryBlob.range(bytes, hull.faceOffset, 1, hull.faceCount, HEADER_BYTES);
        B3GeometryBlob.range(bytes, hull.soaVertexOffset, 12, (hull.vertexCount + 7) & ~7, HEADER_BYTES);
        B3GeometryBlob.range(bytes, hull.soaNormalOffset, 12, (hull.faceCount + 7) & ~7, HEADER_BYTES);
        B3GeometryBlob.range(bytes, hull.edgeCosineOffset, 4, hull.edgeCount / 2, HEADER_BYTES);
        hull.vertices = new b3HullVertex[hull.vertexCount];
        hull.points = new b3Vec3[hull.vertexCount];
        for (int i = 0; i < hull.vertexCount; i++) {
            int edge = Byte.toUnsignedInt(bytes.get(hull.vertexOffset + i));
            checkIndex(edge, hull.edgeCount);
            hull.vertices[i] = new b3HullVertex(edge);
            hull.points[i] = B3GeometryBlob.vec(bytes, hull.pointOffset + 12 * i);
        }
        hull.edges = new b3HullHalfEdge[hull.edgeCount];
        for (int i = 0; i < hull.edgeCount; i++) {
            int offset = hull.edgeOffset + 4 * i;
            b3HullHalfEdge edge = new b3HullHalfEdge(Byte.toUnsignedInt(bytes.get(offset)),
                    Byte.toUnsignedInt(bytes.get(offset + 1)), Byte.toUnsignedInt(bytes.get(offset + 2)),
                    Byte.toUnsignedInt(bytes.get(offset + 3)));
            checkIndex(edge.next, hull.edgeCount);
            checkIndex(edge.origin, hull.vertexCount);
            checkIndex(edge.face, hull.faceCount);
            if (edge.twin != (i ^ 1)) {
                throw new IllegalArgumentException("hull edges must be twin-paired");
            }
            hull.edges[i] = edge;
        }
        hull.faces = new b3HullFace[hull.faceCount];
        hull.planes = new b3Plane[hull.faceCount];
        for (int i = 0; i < hull.faceCount; i++) {
            int edge = Byte.toUnsignedInt(bytes.get(hull.faceOffset + i));
            checkIndex(edge, hull.edgeCount);
            hull.faces[i] = new b3HullFace(edge);
            int offset = hull.planeOffset + 16 * i;
            hull.planes[i] = new b3Plane(B3GeometryBlob.vec(bytes, offset), bytes.getFloat(offset + 12));
        }
        int vertexStride = (hull.vertexCount + 7) & ~7;
        int normalStride = (hull.faceCount + 7) & ~7;
        hull.vx = readAxis(bytes, hull.soaVertexOffset, vertexStride);
        hull.vy = readAxis(bytes, hull.soaVertexOffset + 4 * vertexStride, vertexStride);
        hull.vz = readAxis(bytes, hull.soaVertexOffset + 8 * vertexStride, vertexStride);
        hull.nx = readAxis(bytes, hull.soaNormalOffset, normalStride);
        hull.ny = readAxis(bytes, hull.soaNormalOffset + 4 * normalStride, normalStride);
        hull.nz = readAxis(bytes, hull.soaNormalOffset + 8 * normalStride, normalStride);
        hull.edgeCosines = new float[hull.edgeCount / 2];
        for (int i = 0; i < hull.edgeCosines.length; i++) {
            hull.edgeCosines[i] = bytes.getFloat(hull.edgeCosineOffset + 4 * i);
        }
        boolean[] visited = new boolean[hull.edgeCount];
        for (int face = 0; face < hull.faceCount; face++) {
            int first = hull.faces[face].edge;
            int edge = first;
            int count = 0;
            do {
                if (visited[edge] || hull.edges[edge].face != face) {
                    throw new IllegalArgumentException("invalid hull face cycle");
                }
                visited[edge] = true;
                edge = hull.edges[edge].next;
                count++;
            } while (edge != first);
            if (count < 3) {
                throw new IllegalArgumentException("hull faces require at least three edges");
            }
        }
        for (boolean visit : visited) {
            if (!visit) {
                throw new IllegalArgumentException("hull contains unreachable edges");
            }
        }
        return hull;
    }

    static byte[] write(b3HullData hull, boolean clearHash) {
        if (hull == null || hull.vertexCount < 4 || hull.vertexCount > 128
                || hull.faceCount < 4 || hull.faceCount > 128 || hull.edgeCount < 12
                || hull.edgeCount > 256 || (hull.edgeCount & 1) != 0
                || hull.vertices.length < hull.vertexCount || hull.points.length < hull.vertexCount
                || hull.edges.length < hull.edgeCount || hull.planes.length < hull.faceCount
                || hull.faces.length < hull.faceCount) {
            throw new IllegalArgumentException("hull exceeds the current native layout limits");
        }
        int vertexStride = (hull.vertexCount + 7) & ~7;
        int normalStride = (hull.faceCount + 7) & ~7;
        int vertexOffset = HEADER_BYTES;
        int pointOffset = vertexOffset + align8(hull.vertexCount);
        int edgeOffset = pointOffset + align8(12 * hull.vertexCount);
        int planeOffset = edgeOffset + align8(4 * hull.edgeCount);
        int faceOffset = planeOffset + align8(16 * hull.faceCount);
        int soaVertexOffset = faceOffset + align8(hull.faceCount);
        int soaNormalOffset = soaVertexOffset + align8(12 * vertexStride);
        int edgeCosineOffset = soaNormalOffset + align8(12 * normalStride);
        int byteCount = edgeCosineOffset + align8(4 * (hull.edgeCount / 2));
        ByteBuffer bytes = ByteBuffer.allocate(byteCount).order(ByteOrder.LITTLE_ENDIAN);
        bytes.putLong(0, VERSION);
        putVec3(bytes, 16, hull.aabb.lowerBound);
        putVec3(bytes, 28, hull.aabb.upperBound);
        bytes.putFloat(40, hull.surfaceArea);
        bytes.putFloat(44, hull.volume);
        bytes.putFloat(48, hull.innerRadius);
        putVec3(bytes, 52, hull.center);
        putVec3(bytes, 64, hull.centralInertia.cx);
        putVec3(bytes, 76, hull.centralInertia.cy);
        putVec3(bytes, 88, hull.centralInertia.cz);
        bytes.putInt(100, hull.vertexCount);
        bytes.putInt(104, vertexOffset);
        bytes.putInt(108, pointOffset);
        bytes.putInt(112, hull.edgeCount);
        bytes.putInt(116, edgeOffset);
        bytes.putInt(120, hull.faceCount);
        bytes.putInt(124, planeOffset);
        bytes.putInt(128, faceOffset);
        bytes.putInt(132, soaVertexOffset);
        bytes.putInt(136, soaNormalOffset);
        bytes.putInt(140, edgeCosineOffset);
        bytes.putInt(144, byteCount);
        for (int i = 0; i < hull.vertexCount; i++) {
            checkIndex(hull.vertices[i].edge, hull.edgeCount);
            bytes.put(vertexOffset + i, (byte) hull.vertices[i].edge);
            putVec3(bytes, pointOffset + 12 * i, hull.points[i]);
        }
        for (int i = 0; i < hull.edgeCount; i++) {
            b3HullHalfEdge edge = hull.edges[i];
            checkIndex(edge.next, hull.edgeCount);
            checkIndex(edge.twin, hull.edgeCount);
            checkIndex(edge.origin, hull.vertexCount);
            checkIndex(edge.face, hull.faceCount);
            if (edge.twin != (i ^ 1)) {
                throw new IllegalArgumentException("hull edges must be twin-paired");
            }
            int offset = edgeOffset + 4 * i;
            bytes.put(offset, (byte) edge.next);
            bytes.put(offset + 1, (byte) edge.twin);
            bytes.put(offset + 2, (byte) edge.origin);
            bytes.put(offset + 3, (byte) edge.face);
        }
        for (int i = 0; i < hull.faceCount; i++) {
            checkIndex(hull.faces[i].edge, hull.edgeCount);
            bytes.put(faceOffset + i, (byte) hull.faces[i].edge);
            putVec3(bytes, planeOffset + 16 * i, hull.planes[i].normal);
            bytes.putFloat(planeOffset + 16 * i + 12, hull.planes[i].offset);
        }
        if (hull.vx.length == vertexStride && hull.vy.length == vertexStride
                && hull.vz.length == vertexStride) {
            putAxes(bytes, soaVertexOffset, hull.vx, hull.vy, hull.vz);
        } else {
            for (int i = 0; i < vertexStride; i++) {
                b3Vec3 point = hull.points[i < hull.vertexCount ? i : 0];
                putSoa(bytes, soaVertexOffset, vertexStride, i, point);
            }
        }
        if (hull.nx.length == normalStride && hull.ny.length == normalStride
                && hull.nz.length == normalStride) {
            putAxes(bytes, soaNormalOffset, hull.nx, hull.ny, hull.nz);
        } else {
            for (int i = 0; i < hull.faceCount; i++) {
                putSoa(bytes, soaNormalOffset, normalStride, i, hull.planes[i].normal);
            }
        }
        for (int i = 0; i < hull.edgeCount; i += 2) {
            b3HullHalfEdge edge = hull.edges[i];
            b3Vec3 first = hull.planes[edge.face].normal;
            b3Vec3 second = hull.planes[hull.edges[edge.twin].face].normal;
            float cosine = hull.edgeCosines.length == hull.edgeCount / 2
                    ? hull.edgeCosines[i / 2]
                    : B3.b3Dot(first, second);
            bytes.putFloat(edgeCosineOffset + 2 * i, cosine);
        }
        if (!clearHash) {
            bytes.putLong(8, B3.b3Hash64NonZero(bytes.array(), byteCount));
        }
        return bytes.array();
    }

    private static float[] readAxis(ByteBuffer bytes, int offset, int count) {
        float[] result = new float[count];
        for (int i = 0; i < count; i++) {
            result[i] = bytes.getFloat(offset + 4 * i);
        }
        return result;
    }

    private static void putAxes(ByteBuffer bytes, int offset, float[] x, float[] y, float[] z) {
        int stride = x.length;
        for (int i = 0; i < stride; i++) {
            bytes.putFloat(offset + 4 * i, x[i]);
            bytes.putFloat(offset + 4 * (stride + i), y[i]);
            bytes.putFloat(offset + 4 * (2 * stride + i), z[i]);
        }
    }

    private static void putSoa(ByteBuffer bytes, int offset, int stride, int index, b3Vec3 value) {
        bytes.putFloat(offset + 4 * index, value.x);
        bytes.putFloat(offset + 4 * (stride + index), value.y);
        bytes.putFloat(offset + 4 * (2 * stride + index), value.z);
    }

    private static void putVec3(ByteBuffer bytes, int offset, b3Vec3 value) {
        bytes.putFloat(offset, value.x);
        bytes.putFloat(offset + 4, value.y);
        bytes.putFloat(offset + 8, value.z);
    }

    private static int align8(int value) {
        return (value + 7) & ~7;
    }

    private static void checkIndex(int index, int count) {
        if (index < 0 || index >= count) {
            throw new IllegalArgumentException("invalid hull topology index");
        }
    }
}
