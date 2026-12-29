package org.box3d4j;

import static org.box3d4j.B3.B3_MAX_CHILD_SHAPES;
import static org.box3d4j.B3.b3AABB_Contains;
import static org.box3d4j.B3.b3ComputeCapsuleAABB;
import static org.box3d4j.B3.b3ComputeHullAABB;
import static org.box3d4j.B3.b3ComputeMeshAABB;
import static org.box3d4j.B3.b3ComputeSphereAABB;
import static org.box3d4j.B3.b3IsValidAABB;
import static org.box3d4j.B3.b3IsValidFloat;
import static org.box3d4j.B3.b3IsValidTransform;
import static org.box3d4j.B3.b3IsValidVec3;
import static org.box3d4j.B3.b3Transform_identity;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * The compact compound layout at upstream f36d061, with 16-bit material maps.
 */
final class B3CompoundFormat {
    static final long VERSION = 0x9e4b17d3a25c68f1L ^ B3MeshFormat.VERSION ^ B3HullFormat.VERSION;
    static final int HEADER_BYTES = 96;

    static final long CURRENT = 0x9e4b17d3a25c68f1L ^ B3MeshFormat.CURRENT ^ B3HullFormat.VERSION;

    private B3CompoundFormat() {
    }

    static b3CompoundData read(byte[] source) {
        if (source == null || source.length < HEADER_BYTES) {
            throw new IllegalArgumentException("truncated compound header");
        }
        ByteBuffer bytes = ByteBuffer.wrap(source).order(ByteOrder.LITTLE_ENDIAN);
        if (bytes.getLong(0) != VERSION && bytes.getLong(0) != CURRENT) {
            throw new IllegalArgumentException("unsupported compound format version");
        }
        if (bytes.getInt(8) != source.length) {
            throw new IllegalArgumentException("compound byte count does not match its blob");
        }
        b3CompoundData compound = new b3CompoundData();
        compound.version = bytes.getLong(0);
        compound.byteCount = source.length;
        compound.bounds = B3GeometryBlob.bounds(bytes, 12);
        compound.treeHeight = bytes.getInt(36);
        compound.nodeOffset = bytes.getInt(40);
        compound.nodeCount = bytes.getInt(44);
        compound.materialOffset = bytes.getInt(48);
        compound.materialCount = bytes.getInt(52);
        compound.capsuleOffset = bytes.getInt(56);
        compound.capsuleCount = bytes.getInt(60);
        compound.hullOffset = bytes.getInt(64);
        compound.hullCount = bytes.getInt(68);
        compound.sharedHullCount = bytes.getInt(72);
        compound.meshOffset = bytes.getInt(76);
        compound.meshCount = bytes.getInt(80);
        compound.sharedMeshCount = bytes.getInt(84);
        compound.sphereOffset = bytes.getInt(88);
        compound.sphereCount = bytes.getInt(92);
        long shapeCount = (long) compound.capsuleCount + compound.hullCount + compound.meshCount
                + compound.sphereCount;
        if (compound.capsuleCount < 0 || compound.hullCount < 0 || compound.meshCount < 0
                || compound.sphereCount < 0
                || shapeCount <= 0 || shapeCount >= B3_MAX_CHILD_SHAPES
                || compound.nodeCount != 2 * shapeCount
                || compound.materialCount <= 0 || compound.materialCount > 65535
                || compound.sharedHullCount < 0 || compound.sharedHullCount > compound.hullCount
                || compound.sharedMeshCount < 0 || compound.sharedMeshCount > compound.meshCount) {
            throw new IllegalArgumentException("invalid compound counts");
        }
        B3GeometryBlob.range(bytes, compound.nodeOffset, 32, compound.nodeCount, HEADER_BYTES);
        B3GeometryBlob.range(bytes, compound.materialOffset, 40, compound.materialCount, HEADER_BYTES);
        B3GeometryBlob.range(bytes, compound.capsuleOffset, 32, compound.capsuleCount, HEADER_BYTES);
        B3GeometryBlob.range(bytes, compound.hullOffset, 36, compound.hullCount, HEADER_BYTES);
        B3GeometryBlob.range(bytes, compound.meshOffset, 52, compound.meshCount, HEADER_BYTES);
        B3GeometryBlob.range(bytes, compound.sphereOffset, 20, compound.sphereCount, HEADER_BYTES);
        compound.tree = readTree(bytes, compound.nodeOffset, compound.nodeCount);
        if (compound.treeHeight != compound.tree.nodes[0].height()
                || !sameBounds(compound.bounds, compound.tree.nodes[0].aabb)) {
            throw new IllegalArgumentException("compound tree header does not match its root");
        }
        compound.materials = new b3SurfaceMaterial[compound.materialCount];
        for (int i = 0; i < compound.materialCount; i++) {
            int offset = compound.materialOffset + 40 * i;
            b3SurfaceMaterial material = new b3SurfaceMaterial();
            material.friction = bytes.getFloat(offset);
            material.restitution = bytes.getFloat(offset + 4);
            material.rollingResistance = bytes.getFloat(offset + 8);
            material.tangentVelocity = B3GeometryBlob.vec(bytes, offset + 12);
            material.userMaterialId = bytes.getLong(offset + 24);
            material.customColor = bytes.getInt(offset + 32);
            material.padding = bytes.getInt(offset + 36);
            compound.materials[i] = material;
        }
        compound.capsules = new b3CompoundCapsule[compound.capsuleCount];
        for (int i = 0; i < compound.capsuleCount; i++) {
            int offset = compound.capsuleOffset + 32 * i;
            b3CompoundCapsule capsule = new b3CompoundCapsule();
            capsule.capsule = new b3Capsule(B3GeometryBlob.vec(bytes, offset),
                    B3GeometryBlob.vec(bytes, offset + 12), bytes.getFloat(offset + 24));
            capsule.materialIndex = materialIndex(bytes, offset + 28, compound.materialCount);
            capsule.padding = Short.toUnsignedInt(bytes.getShort(offset + 30));
            if (!b3IsValidVec3(capsule.capsule.center1) || !b3IsValidVec3(capsule.capsule.center2)
                    || !b3IsValidFloat(capsule.capsule.radius) || capsule.capsule.radius < 0) {
                throw new IllegalArgumentException("invalid compound capsule");
            }
            compound.capsules[i] = capsule;
        }
        Map<Integer, b3HullData> hulls = new HashMap<>();
        compound.hulls = new b3CompoundHull[compound.hullCount];
        for (int i = 0; i < compound.hullCount; i++) {
            int offset = compound.hullOffset + 36 * i;
            int geometryOffset = bytes.getInt(offset + 28);
            b3CompoundHull hull = new b3CompoundHull();
            hull.transform = transform(bytes, offset);
            hull.hull = hulls.computeIfAbsent(geometryOffset,
                    (Integer key) -> B3HullFormat.read(embedded(bytes, key, B3HullFormat.HEADER_BYTES, 144)));
            hull.materialIndex = materialIndex(bytes, offset + 32, compound.materialCount);
            hull.padding = Short.toUnsignedInt(bytes.getShort(offset + 34));
            compound.hulls[i] = hull;
        }
        Map<Integer, b3MeshData> meshes = new HashMap<>();
        compound.meshes = new b3CompoundMesh[compound.meshCount];
        for (int i = 0; i < compound.meshCount; i++) {
            int offset = compound.meshOffset + 52 * i;
            int geometryOffset = bytes.getInt(offset + 40);
            b3CompoundMesh mesh = new b3CompoundMesh();
            mesh.transform = transform(bytes, offset);
            mesh.scale = B3GeometryBlob.vec(bytes, offset + 28);
            if (!b3IsValidVec3(mesh.scale)) {
                throw new IllegalArgumentException("invalid compound mesh scale");
            }
            mesh.meshData = meshes.computeIfAbsent(geometryOffset,
                    (Integer key) -> B3MeshFormat.read(embedded(bytes, key, B3MeshFormat.HEADER_BYTES, 16)));
            int mapOffset = bytes.getInt(offset + 44);
            int count = bytes.getInt(offset + 48);
            if (count != mesh.meshData.materialCount || count <= 0 || count > 256 || (mapOffset & 1) != 0
                    || mapOffset < HEADER_BYTES || mapOffset > source.length - 2L * count) {
                throw new IllegalArgumentException("invalid compound mesh material map");
            }
            mesh.materialCount = count;
            mesh.materialIndices = new int[count];
            for (int j = 0; j < count; j++) {
                mesh.materialIndices[j] = materialIndex(bytes, mapOffset + 2 * j, compound.materialCount);
            }
            compound.meshes[i] = mesh;
        }
        if (hulls.size() != compound.sharedHullCount || meshes.size() != compound.sharedMeshCount) {
            throw new IllegalArgumentException(
                    "compound shared geometry count does not match its references");
        }
        compound.spheres = new b3CompoundSphere[compound.sphereCount];
        for (int i = 0; i < compound.sphereCount; i++) {
            int offset = compound.sphereOffset + 20 * i;
            b3CompoundSphere sphere = new b3CompoundSphere();
            sphere.sphere = new b3Sphere(B3GeometryBlob.vec(bytes, offset), bytes.getFloat(offset + 12));
            sphere.materialIndex = materialIndex(bytes, offset + 16, compound.materialCount);
            sphere.padding = Short.toUnsignedInt(bytes.getShort(offset + 18));
            if (!b3IsValidVec3(sphere.sphere.center) || !b3IsValidFloat(sphere.sphere.radius)
                    || sphere.sphere.radius < 0) {
                throw new IllegalArgumentException("invalid compound sphere");
            }
            compound.spheres[i] = sphere;
        }
        return compound;
    }

    private static b3DynamicTree readTree(ByteBuffer bytes, int offset, int count) {
        b3DynamicTree tree = new b3DynamicTree();
        tree.version = B3PairedTree.VERSION;
        tree.nodeEnd = tree.nodeCapacity = count;
        tree.nodes = new b3TreeNode[count];
        tree.dfsOrdered = true;
        for (int i = 0; i < count; i++) {
            int entry = offset + 32 * i;
            tree.nodes[i] = new b3TreeNode(
                    new b3AABB(B3GeometryBlob.vec(bytes, entry), B3GeometryBlob.vec(bytes, entry + 12)),
                    bytes.getInt(entry + 24), bytes.getInt(entry + 28));
        }
        if (tree.nodes[1].flagIndex != B3PairedTree.EMPTY) {
            throw new IllegalArgumentException("compound sentinel node is not empty");
        }
        boolean[] visited = new boolean[count];
        boolean[] leaves = new boolean[count / 2];
        visited[0] = visited[1] = true;
        for (int i = 0; i < count; i++) {
            if (i == 1) {
                continue;
            }
            b3TreeNode node = tree.nodes[i];
            if (!visited[i] || !b3IsValidAABB(node.aabb) || (node.flagIndex & B3PairedTree.MOVED) != 0) {
                throw new IllegalArgumentException("invalid compound tree topology");
            }
            if (node.leaf()) {
                int id = node.index();
                if (id >= leaves.length || leaves[id] || node.shapeIndex != id) {
                    throw new IllegalArgumentException("invalid compound leaf");
                }
                leaves[id] = true;
            } else {
                int pair = node.index();
                if (pair <= i || (pair & 1) != 0 || pair >= count || visited[pair] || visited[pair + 1]) {
                    throw new IllegalArgumentException("invalid compound child pair");
                }
                b3TreeNode first = tree.nodes[pair];
                b3TreeNode second = tree.nodes[pair + 1];
                if (node.height() != 1 + Math.max(first.height(), second.height())
                        || !b3AABB_Contains(node.aabb, first.aabb)
                        || !b3AABB_Contains(node.aabb, second.aabb)) {
                    throw new IllegalArgumentException("invalid compound node bounds or height");
                }
                visited[pair] = visited[pair + 1] = true;
            }
        }
        for (boolean leaf : leaves) {
            if (!leaf) {
                throw new IllegalArgumentException("compound tree has missing leaves");
            }
        }
        tree.proxyCount = count / 2;
        return tree;
    }

    private static boolean sameBounds(b3AABB first, b3AABB second) {
        return first.lowerBound.x == second.lowerBound.x && first.lowerBound.y == second.lowerBound.y
                && first.lowerBound.z == second.lowerBound.z && first.upperBound.x == second.upperBound.x
                && first.upperBound.y == second.upperBound.y && first.upperBound.z == second.upperBound.z;
    }

    private static byte[] embedded(ByteBuffer bytes, int offset, int headerBytes, int sizeOffset) {
        B3GeometryBlob.range(bytes, offset, 1, headerBytes, HEADER_BYTES);
        int size = bytes.getInt(offset + sizeOffset);
        B3GeometryBlob.range(bytes, offset, 1, size, HEADER_BYTES);
        if (size < headerBytes) {
            throw new IllegalArgumentException("truncated shared compound geometry");
        }
        return java.util.Arrays.copyOfRange(bytes.array(), offset, offset + size);
    }

    private static int materialIndex(ByteBuffer bytes, int offset, int count) {
        int index = Short.toUnsignedInt(bytes.getShort(offset));
        if (index >= count) {
            throw new IllegalArgumentException("invalid compound material index");
        }
        return index;
    }

    private static b3Transform transform(ByteBuffer bytes, int offset) {
        b3Transform transform = new b3Transform(B3GeometryBlob.vec(bytes, offset),
                new b3Quat(B3GeometryBlob.vec(bytes, offset + 12), bytes.getFloat(offset + 24)));
        if (!b3IsValidTransform(transform)) {
            throw new IllegalArgumentException("invalid compound child transform");
        }
        return transform;
    }

    static byte[] write(b3CompoundData compound) {
        return write(compound, compound != null && compound.version == CURRENT);
    }

    static byte[] write(b3CompoundData compound, boolean revised) {
        if (compound == null || compound.materialCount <= 0 || compound.materialCount > 65535
                || compound.materials.length < compound.materialCount
                || compound.capsuleCount != compound.capsules.length
                || compound.hullCount != compound.hulls.length
                || compound.meshCount != compound.meshes.length
                || compound.sphereCount != compound.spheres.length) {
            throw new IllegalArgumentException("compound arrays do not match their declared counts");
        }
        int shapeCount = Math.addExact(Math.addExact(compound.capsuleCount, compound.hullCount),
                Math.addExact(compound.meshCount, compound.sphereCount));
        if (shapeCount <= 0 || shapeCount >= B3_MAX_CHILD_SHAPES) {
            throw new IllegalArgumentException("compound child count is out of range");
        }
        b3AABB[] boxes = new b3AABB[shapeCount];
        int child = 0;
        for (b3CompoundCapsule capsule : compound.capsules) {
            boxes[child++] = b3ComputeCapsuleAABB(capsule.capsule, b3Transform_identity);
        }
        for (b3CompoundHull hull : compound.hulls) {
            boxes[child++] = b3ComputeHullAABB(hull.hull, hull.transform);
        }
        for (b3CompoundMesh mesh : compound.meshes) {
            boxes[child++] = b3ComputeMeshAABB(mesh.meshData, mesh.transform, mesh.scale);
        }
        for (b3CompoundSphere sphere : compound.spheres) {
            boxes[child++] = b3ComputeSphereAABB(sphere.sphere, b3Transform_identity);
        }
        b3TreeNode[] nodes;
        if (compound.version == VERSION || compound.version == CURRENT) {
            if (compound.tree == null || compound.tree.nodes == null
                    || compound.tree.nodes.length != 2 * shapeCount) {
                throw new IllegalArgumentException("invalidated compound tree");
            }
            nodes = compound.tree.nodes;
        } else if (compound.tree != null && compound.tree.version == B3PairedTree.VERSION) {
            nodes = java.util.Arrays.copyOf(compound.tree.nodes, compound.tree.nodeEnd);
        } else {
            nodes = B3PairedTree.build(boxes);
        }
        Blobs hulls = new Blobs(compound.hullCount);
        Blobs meshes = new Blobs(compound.meshCount);
        for (int i = 0; i < compound.hullCount; i++) {
            hulls.add(i, B3HullFormat.write(compound.hulls[i].hull, false));
        }
        long meshMaterialTotal = 0;
        for (int i = 0; i < compound.meshCount; i++) {
            b3CompoundMesh mesh = compound.meshes[i];
            int count = mesh.meshData.materialCount;
            if (count <= 0 || count > 256 || mesh.materialIndices.length < count) {
                throw new IllegalArgumentException("compound mesh material map does not cover its mesh");
            }
            meshMaterialTotal += count;
            meshes.add(i, B3MeshFormat.write(mesh.meshData, false, revised));
        }
        long nodeOffset = HEADER_BYTES;
        long materialOffset = nodeOffset + align8(32L * nodes.length);
        long capsuleOffset = materialOffset + align8(40L * compound.materialCount);
        long hullOffset = capsuleOffset + align8(32L * compound.capsuleCount);
        long cursor = hullOffset + align8(36L * compound.hullCount);
        cursor = hulls.place(cursor);
        long meshOffset = cursor;
        cursor += align8(52L * compound.meshCount);
        long meshMapOffset = cursor;
        cursor += align8(2 * meshMaterialTotal);
        cursor = meshes.place(cursor);
        long sphereOffset = cursor;
        long byteCount = sphereOffset + align8(20L * compound.sphereCount);
        if (byteCount > Integer.MAX_VALUE) {
            throw new IllegalArgumentException("compound blob exceeds the native 32-bit size limit");
        }
        ByteBuffer bytes = ByteBuffer.allocate((int) byteCount).order(ByteOrder.LITTLE_ENDIAN);
        bytes.putLong(0, revised ? CURRENT : VERSION);
        bytes.putInt(8, (int) byteCount);
        putVec(bytes, 12, nodes[0].aabb.lowerBound);
        putVec(bytes, 24, nodes[0].aabb.upperBound);
        bytes.putInt(36, nodes[0].height());
        bytes.putInt(40, (int) nodeOffset);
        bytes.putInt(44, nodes.length);
        bytes.putInt(48, (int) materialOffset);
        bytes.putInt(52, compound.materialCount);
        bytes.putInt(56, (int) capsuleOffset);
        bytes.putInt(60, compound.capsuleCount);
        bytes.putInt(64, (int) hullOffset);
        bytes.putInt(68, compound.hullCount);
        bytes.putInt(72, hulls.values.size());
        bytes.putInt(76, (int) meshOffset);
        bytes.putInt(80, compound.meshCount);
        bytes.putInt(84, meshes.values.size());
        bytes.putInt(88, (int) sphereOffset);
        bytes.putInt(92, compound.sphereCount);
        bytes.position((int) nodeOffset);
        bytes.put(B3PairedTree.write(nodes));
        for (int i = 0; i < compound.materialCount; i++) {
            putMaterial(bytes, (int) materialOffset + 40 * i, compound.materials[i]);
        }
        for (int i = 0; i < compound.capsuleCount; i++) {
            b3CompoundCapsule capsule = compound.capsules[i];
            int offset = (int) capsuleOffset + 32 * i;
            putVec(bytes, offset, capsule.capsule.center1);
            putVec(bytes, offset + 12, capsule.capsule.center2);
            bytes.putFloat(offset + 24, capsule.capsule.radius);
            putMaterialIndex(bytes, offset + 28, capsule.materialIndex, compound.materialCount);
            bytes.putShort(offset + 30, (short) capsule.padding);
        }
        for (int i = 0; i < compound.hullCount; i++) {
            b3CompoundHull hull = compound.hulls[i];
            int offset = (int) hullOffset + 36 * i;
            putTransform(bytes, offset, hull.transform);
            bytes.putInt(offset + 28, hulls.offset(i));
            putMaterialIndex(bytes, offset + 32, hull.materialIndex, compound.materialCount);
            bytes.putShort(offset + 34, (short) hull.padding);
        }
        hulls.write(bytes);
        int map = (int) meshMapOffset;
        for (int i = 0; i < compound.meshCount; i++) {
            b3CompoundMesh mesh = compound.meshes[i];
            int offset = (int) meshOffset + 52 * i;
            int count = mesh.meshData.materialCount;
            putTransform(bytes, offset, mesh.transform);
            putVec(bytes, offset + 28, mesh.scale);
            bytes.putInt(offset + 40, meshes.offset(i));
            bytes.putInt(offset + 44, map);
            bytes.putInt(offset + 48, count);
            for (int j = 0; j < count; j++, map += 2) {
                putMaterialIndex(bytes, map, mesh.materialIndices[j], compound.materialCount);
            }
        }
        meshes.write(bytes);
        for (int i = 0; i < compound.sphereCount; i++) {
            b3CompoundSphere sphere = compound.spheres[i];
            int offset = (int) sphereOffset + 20 * i;
            putVec(bytes, offset, sphere.sphere.center);
            bytes.putFloat(offset + 12, sphere.sphere.radius);
            putMaterialIndex(bytes, offset + 16, sphere.materialIndex, compound.materialCount);
            bytes.putShort(offset + 18, (short) sphere.padding);
        }
        return bytes.array();
    }

    private static final class Blobs {
        final List<byte[]> values = new ArrayList<>();
        final List<Integer> offsets = new ArrayList<>();
        final Map<ByteBuffer, Integer> ids = new HashMap<>();
        final int[] instances;

        Blobs(int count) {
            instances = new int[count];
        }

        void add(int instance, byte[] value) {
            ByteBuffer key = ByteBuffer.wrap(value);
            Integer id = ids.get(key);
            if (id == null) {
                id = values.size();
                ids.put(key, id);
                values.add(value);
            }
            instances[instance] = id;
        }

        long place(long cursor) {
            for (byte[] value : values) {
                if (cursor > Integer.MAX_VALUE) {
                    throw new IllegalArgumentException("compound blob exceeds the native 32-bit size limit");
                }
                offsets.add((int) cursor);
                cursor += align8(value.length);
            }
            return cursor;
        }

        int offset(int instance) {
            return offsets.get(instances[instance]);
        }

        void write(ByteBuffer bytes) {
            for (int i = 0; i < values.size(); i++) {
                bytes.position(offsets.get(i));
                bytes.put(values.get(i));
            }
        }
    }

    private static void putMaterialIndex(ByteBuffer bytes, int offset, int index, int count) {
        if (index < 0 || index >= count) {
            throw new IllegalArgumentException("invalid compound material index");
        }
        bytes.putShort(offset, (short) index);
    }

    private static void putMaterial(ByteBuffer bytes, int offset, b3SurfaceMaterial material) {
        bytes.putFloat(offset, material.friction);
        bytes.putFloat(offset + 4, material.restitution);
        bytes.putFloat(offset + 8, material.rollingResistance);
        putVec(bytes, offset + 12, material.tangentVelocity);
        bytes.putLong(offset + 24, material.userMaterialId);
        bytes.putInt(offset + 32, material.customColor);
        bytes.putInt(offset + 36, material.padding);
    }

    private static void putTransform(ByteBuffer bytes, int offset, b3Transform value) {
        putVec(bytes, offset, value.p);
        putVec(bytes, offset + 12, value.q.v);
        bytes.putFloat(offset + 24, value.q.s);
    }

    private static void putVec(ByteBuffer bytes, int offset, b3Vec3 value) {
        bytes.putFloat(offset, value.x);
        bytes.putFloat(offset + 4, value.y);
        bytes.putFloat(offset + 8, value.z);
    }

    private static long align8(long value) {
        return (value + 7) & ~7L;
    }
}
