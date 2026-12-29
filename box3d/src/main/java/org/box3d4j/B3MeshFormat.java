package org.box3d4j;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;

/**
 * The self-contained mesh layouts from Box3D f36d061 and 804557e.
 */
final class B3MeshFormat {
    static final long VERSION = 0xaaab9a00f1a8aaf7L;
    static final long CURRENT = 0x24aa0bf74682501dL;
    static final int HEADER_BYTES = 96;

    private B3MeshFormat() {
    }

    static b3MeshData read(byte[] source) {
        boolean current = source != null && source.length >= 8
                && ByteBuffer.wrap(source).order(ByteOrder.LITTLE_ENDIAN).getLong(0) == CURRENT;
        int header = current ? 104 : HEADER_BYTES;
        ByteBuffer bytes = B3GeometryBlob.open(source, current ? CURRENT : VERSION, header, 16);
        b3MeshData mesh = new b3MeshData();
        mesh.version = current ? CURRENT : VERSION;
        mesh.hash = bytes.getLong(8);
        mesh.byteCount = bytes.getInt(16);
        mesh.bounds = B3GeometryBlob.bounds(bytes, 20);
        mesh.surfaceArea = bytes.getFloat(44);
        mesh.treeHeight = bytes.getInt(48);
        mesh.degenerateCount = bytes.getInt(52);
        mesh.nodeOffset = bytes.getInt(56);
        mesh.nodeCount = bytes.getInt(60);
        mesh.vertexOffset = bytes.getInt(64);
        mesh.vertexCount = bytes.getInt(68);
        mesh.triangleOffset = bytes.getInt(72);
        mesh.triangleCount = bytes.getInt(76);
        mesh.materialOffset = bytes.getInt(80);
        mesh.materialCount = bytes.getInt(84);
        mesh.flagsOffset = bytes.getInt(88);
        if (current) {
            mesh.edgeAngleOffset = bytes.getInt(92);
            mesh.vertexFlagOffset = bytes.getInt(96);
            mesh.vertexRingOffset = bytes.getInt(100);
        } else {
            mesh.padding = bytes.getInt(92);
        }
        if (mesh.nodeCount <= 0 || mesh.vertexCount < 3 || mesh.triangleCount <= 0
                || mesh.materialCount < 1 || mesh.materialCount > 256) {
            throw new IllegalArgumentException("invalid mesh counts");
        }
        B3GeometryBlob.range(bytes, mesh.nodeOffset, 32, mesh.nodeCount, header);
        B3GeometryBlob.range(bytes, mesh.vertexOffset, 12, mesh.vertexCount, header);
        B3GeometryBlob.range(bytes, mesh.triangleOffset, 12, mesh.triangleCount, header);
        B3GeometryBlob.range(bytes, mesh.materialOffset, 1, mesh.triangleCount, header);
        B3GeometryBlob.range(bytes, mesh.flagsOffset, 1, mesh.triangleCount, header);
        mesh.nodes = new b3MeshNode[mesh.nodeCount];
        for (int i = 0; i < mesh.nodeCount; i++) {
            int offset = mesh.nodeOffset + 32 * i;
            b3MeshNode node = new b3MeshNode();
            node.lowerBound = B3GeometryBlob.vec(bytes, offset);
            node.data = bytes.getInt(offset + 12);
            node.upperBound = B3GeometryBlob.vec(bytes, offset + 16);
            node.triangleOffset = bytes.getInt(offset + 28);
            if ((node.data & 3) == 3) {
                node.type = 3;
                node.triangleCount = node.data >>> 2;
                if (node.triangleCount <= 0 || node.triangleCount > 8 || node.triangleOffset < 0
                        || (long) node.triangleOffset + node.triangleCount > mesh.triangleCount) {
                    throw new IllegalArgumentException("invalid mesh leaf triangles");
                }
            } else {
                node.axis = node.data & 3;
                node.childOffset = node.data >>> 2;
                if (node.childOffset < 2 || (long) i + node.childOffset >= mesh.nodeCount) {
                    throw new IllegalArgumentException("invalid mesh child offset");
                }
            }
            mesh.nodes[i] = node;
        }
        mesh.vertices = new b3Vec3[mesh.vertexCount];
        for (int i = 0; i < mesh.vertexCount; i++) {
            mesh.vertices[i] = B3GeometryBlob.vec(bytes, mesh.vertexOffset + 12 * i);
        }
        mesh.triangles = new b3MeshTriangle[mesh.triangleCount];
        mesh.materialIndices = new byte[mesh.triangleCount];
        mesh.flags = new byte[mesh.triangleCount];
        for (int i = 0; i < mesh.triangleCount; i++) {
            int offset = mesh.triangleOffset + 12 * i;
            int first = bytes.getInt(offset);
            int second = bytes.getInt(offset + 4);
            int third = bytes.getInt(offset + 8);
            if (first < 0 || first >= mesh.vertexCount || second < 0 || second >= mesh.vertexCount
                    || third < 0 || third >= mesh.vertexCount) {
                throw new IllegalArgumentException("invalid mesh triangle index");
            }
            mesh.triangles[i] = new b3MeshTriangle(first, second, third);
            mesh.materialIndices[i] = bytes.get(mesh.materialOffset + i);
            if (Byte.toUnsignedInt(mesh.materialIndices[i]) >= mesh.materialCount) {
                throw new IllegalArgumentException("invalid mesh material index");
            }
            mesh.flags[i] = bytes.get(mesh.flagsOffset + i);
        }
        validateTree(mesh);
        if (current && (mesh.edgeAngleOffset != 0 || mesh.vertexFlagOffset != 0 || mesh.vertexRingOffset != 0)) {
            readNeighbors(bytes, mesh, header);
        }
        return mesh;
    }

    private static void readNeighbors(ByteBuffer bytes, b3MeshData mesh, int header) {
        B3GeometryBlob.range(bytes, mesh.edgeAngleOffset, 3, mesh.triangleCount, header);
        B3GeometryBlob.range(bytes, mesh.vertexFlagOffset, 1, mesh.vertexCount, header);
        B3GeometryBlob.range(bytes, mesh.vertexRingOffset, 4, mesh.vertexCount + 1L, header);
        mesh.edgeAngles = new byte[3 * mesh.triangleCount];
        mesh.vertexFlags = new byte[mesh.vertexCount];
        bytes.position(mesh.edgeAngleOffset).get(mesh.edgeAngles);
        bytes.position(mesh.vertexFlagOffset).get(mesh.vertexFlags);
        mesh.ringStarts = new int[mesh.vertexCount + 1];
        int first = Math.toIntExact(mesh.vertexRingOffset + align8(4L * mesh.ringStarts.length));
        int previous = first;
        for (int i = 0; i <= mesh.vertexCount; ++i) {
            int offset = bytes.getInt(mesh.vertexRingOffset + i * 4);
            if ((i == 0 && offset != first) || offset < previous || offset > bytes.limit() || (offset & 1) != 0) {
                throw new IllegalArgumentException("Invalid mesh vertex ring offset");
            }
            if (offset > previous && Short.toUnsignedInt(bytes.getShort(previous)) >= (offset - previous) / 2) {
                throw new IllegalArgumentException("Invalid mesh cliff count");
            }
            mesh.ringStarts[i] = (offset - first) / 2;
            previous = offset;
        }
        mesh.ringEntries = new short[mesh.ringStarts[mesh.vertexCount]];
        bytes.position(first).asShortBuffer().get(mesh.ringEntries);
    }

    private static void validateTree(b3MeshData mesh) {
        boolean[] visited = new boolean[mesh.nodeCount];
        boolean[] triangles = new boolean[mesh.triangleCount];
        int[] stack = new int[mesh.nodeCount];
        int count = 1;
        while (count > 0) {
            int index = stack[--count];
            if (visited[index]) {
                throw new IllegalArgumentException("mesh nodes must form a tree");
            }
            visited[index] = true;
            b3MeshNode node = mesh.nodes[index];
            if (node.isLeaf()) {
                for (int i = node.triangleOffset; i < node.triangleOffset + node.triangleCount; i++) {
                    if (triangles[i]) {
                        throw new IllegalArgumentException("mesh leaves overlap their triangle ranges");
                    }
                    triangles[i] = true;
                }
            } else {
                if (count > stack.length - 2) {
                    throw new IllegalArgumentException("invalid mesh tree size");
                }
                stack[count++] = index + 1;
                stack[count++] = index + node.childOffset;
            }
        }
        for (boolean visit : visited) {
            if (!visit) {
                throw new IllegalArgumentException("mesh has unreachable nodes");
            }
        }
        for (boolean visit : triangles) {
            if (!visit) {
                throw new IllegalArgumentException("mesh has unreachable triangles");
            }
        }
    }

    static byte[] write(b3MeshData mesh, boolean clearHash) {
        return write(mesh, clearHash, mesh != null && mesh.version == CURRENT);
    }

    static byte[] write(b3MeshData mesh, boolean clearHash, boolean current) {
        if (mesh == null || mesh.nodeCount <= 0 || mesh.vertexCount < 3 || mesh.triangleCount <= 0
                || mesh.nodes.length < mesh.nodeCount || mesh.vertices.length < mesh.vertexCount
                || mesh.triangles.length < mesh.triangleCount
                || mesh.materialIndices.length < mesh.triangleCount
                || mesh.flags.length < mesh.triangleCount) {
            throw new IllegalArgumentException("mesh arrays are shorter than the declared geometry");
        }
        long nodes = current ? 104 : HEADER_BYTES;
        long vertices = nodes + align8(32L * mesh.nodeCount);
        long triangles = vertices + align8(12L * mesh.vertexCount);
        long materials = triangles + align8(12L * mesh.triangleCount);
        long flags = materials + align8(mesh.triangleCount);
        long size = flags + align8(mesh.triangleCount);
        long angles = size;
        long verticesFlags = angles + align8(3L * mesh.triangleCount);
        long rings = verticesFlags + align8(mesh.vertexCount);
        long entries = rings + align8(4L * (mesh.vertexCount + 1));
        boolean neighbors = current && mesh.edgeAngles != null;
        if (neighbors) {
            size = entries + align8(2L * mesh.ringEntries.length);
        }
        if (size > Integer.MAX_VALUE) {
            throw new IllegalArgumentException("mesh blob exceeds the native 32-bit size limit");
        }
        ByteBuffer bytes = ByteBuffer.allocate((int) size).order(ByteOrder.LITTLE_ENDIAN);
        bytes.putLong(0, current ? CURRENT : VERSION);
        bytes.putInt(16, (int) size);
        putVec(bytes, 20, mesh.bounds.lowerBound);
        putVec(bytes, 32, mesh.bounds.upperBound);
        bytes.putFloat(44, mesh.surfaceArea);
        bytes.putInt(48, mesh.treeHeight);
        bytes.putInt(52, mesh.degenerateCount);
        bytes.putInt(56, (int) nodes);
        bytes.putInt(60, mesh.nodeCount);
        bytes.putInt(64, (int) vertices);
        bytes.putInt(68, mesh.vertexCount);
        bytes.putInt(72, (int) triangles);
        bytes.putInt(76, mesh.triangleCount);
        bytes.putInt(80, (int) materials);
        bytes.putInt(84, mesh.materialCount);
        bytes.putInt(88, (int) flags);
        for (int i = 0; i < mesh.nodeCount; i++) {
            b3MeshNode node = mesh.nodes[i];
            int offset = (int) nodes + 32 * i;
            putVec(bytes, offset, node.lowerBound);
            bytes.putInt(offset + 12,
                    node.isLeaf() ? 3 | node.triangleCount << 2 : node.axis | node.childOffset << 2);
            putVec(bytes, offset + 16, node.upperBound);
            bytes.putInt(offset + 28, node.triangleOffset);
        }
        for (int i = 0; i < mesh.vertexCount; i++) {
            putVec(bytes, (int) vertices + 12 * i, mesh.vertices[i]);
        }
        for (int i = 0; i < mesh.triangleCount; i++) {
            b3MeshTriangle triangle = mesh.triangles[i];
            int offset = (int) triangles + 12 * i;
            bytes.putInt(offset, triangle.index1);
            bytes.putInt(offset + 4, triangle.index2);
            bytes.putInt(offset + 8, triangle.index3);
            bytes.put((int) materials + i, mesh.materialIndices[i]);
            bytes.put((int) flags + i, mesh.flags[i]);
        }
        if (neighbors) {
            bytes.putInt(92, (int) angles);
            bytes.putInt(96, (int) verticesFlags);
            bytes.putInt(100, (int) rings);
            bytes.position((int) angles).put(mesh.edgeAngles);
            bytes.position((int) verticesFlags).put(mesh.vertexFlags);
            for (int i = 0; i <= mesh.vertexCount; i++) {
                bytes.putInt((int) rings + 4 * i, (int) entries + 2 * mesh.ringStarts[i]);
            }
            bytes.position((int) entries).asShortBuffer().put(mesh.ringEntries);
        }
        if (!clearHash) {
            bytes.putLong(8, B3.b3Hash64NonZero(bytes.array(), (int) size));
        }
        return bytes.array();
    }

    private static long align8(long value) {
        return (value + 7) & ~7L;
    }

    private static void putVec(ByteBuffer bytes, int offset, b3Vec3 value) {
        bytes.putFloat(offset, value.x);
        bytes.putFloat(offset + 4, value.y);
        bytes.putFloat(offset + 8, value.z);
    }
}
