package org.box3d4j;

import static org.box3d4j.B3.B3_COMPOUND_VERSION;
import static org.box3d4j.B3.B3_DYNAMIC_TREE_VERSION;
import static org.box3d4j.B3.B3_HULL_VERSION;
import static org.box3d4j.B3.B3_MAX_CHILD_SHAPES;
import static org.box3d4j.B3.B3_MAX_COMPOUND_MESH_MATERIALS;
import static org.box3d4j.B3.B3_MAX_SHAPE_CAST_POINTS;
import static org.box3d4j.B3.B3_MESH_VERSION;
import static org.box3d4j.B3.b3Add;
import static org.box3d4j.B3.b3CollideMoverAndCapsule;
import static org.box3d4j.B3.b3CollideMoverAndHull;
import static org.box3d4j.B3.b3CollideMoverAndMesh;
import static org.box3d4j.B3.b3CollideMoverAndSphere;
import static org.box3d4j.B3.b3CompareHullData;
import static org.box3d4j.B3.b3ComputeCapsuleAABB;
import static org.box3d4j.B3.b3ComputeHullAABB;
import static org.box3d4j.B3.b3ComputeMeshAABB;
import static org.box3d4j.B3.b3ComputeSphereAABB;
import static org.box3d4j.B3.b3DynamicTree_BoxCast;
import static org.box3d4j.B3.b3DynamicTree_Create;
import static org.box3d4j.B3.b3DynamicTree_CreateProxy;
import static org.box3d4j.B3.b3DynamicTree_Query;
import static org.box3d4j.B3.b3DynamicTree_RayCast;
import static org.box3d4j.B3.b3DynamicTree_Rebuild;
import static org.box3d4j.B3.b3InvRotateVector;
import static org.box3d4j.B3.b3InvTransformPoint;
import static org.box3d4j.B3.b3InvertTransform;
import static org.box3d4j.B3.b3MakeAABB;
import static org.box3d4j.B3.b3MakeMatrixFromQuat;
import static org.box3d4j.B3.b3Max;
import static org.box3d4j.B3.b3Min;
import static org.box3d4j.B3.b3MinInt;
import static org.box3d4j.B3.b3MulMV;
import static org.box3d4j.B3.b3OverlapCapsule;
import static org.box3d4j.B3.b3OverlapHull;
import static org.box3d4j.B3.b3OverlapMesh;
import static org.box3d4j.B3.b3OverlapSphere;
import static org.box3d4j.B3.b3RayCastCapsule;
import static org.box3d4j.B3.b3RayCastHull;
import static org.box3d4j.B3.b3RayCastMesh;
import static org.box3d4j.B3.b3RayCastSphere;
import static org.box3d4j.B3.b3RotateVector;
import static org.box3d4j.B3.b3ShapeCastCapsule;
import static org.box3d4j.B3.b3ShapeCastHull;
import static org.box3d4j.B3.b3ShapeCastMesh;
import static org.box3d4j.B3.b3ShapeCastSphere;
import static org.box3d4j.B3.b3Sub;
import static org.box3d4j.B3.b3TransformPoint;
import static org.box3d4j.B3.b3Transform_identity;
import static org.box3d4j.B3.b3_capsuleShape;
import static org.box3d4j.B3.b3_hullShape;
import static org.box3d4j.B3.b3_meshShape;
import static org.box3d4j.B3.b3_sphereShape;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;

/**
 * Direct translation of compound child ownership, sharing, material indexing, and tree construction.
 */
final class B3CompoundPort {
    private B3CompoundPort() {
    }

    static b3CompoundData createCompound(b3CompoundDef def) {
        return createCompound(def, true);
    }

    static b3CompoundData createForCurrentFormat(b3CompoundDef def) {
        return createCompound(def, true);
    }

    private static b3CompoundData createCompound(b3CompoundDef def, boolean currentFormat) {
        validateDefinition(def);
        int convexCount = def.capsuleCount + def.hullCount + def.sphereCount;
        int shapeCount = convexCount + def.meshCount;
        if (shapeCount <= 0 || shapeCount >= B3_MAX_CHILD_SHAPES) {
            throw new IllegalArgumentException("compound child count is out of range");
        }
        b3DynamicTree tree = currentFormat ? B3PairedTree.create(shapeCount)
                : b3DynamicTree_Create(shapeCount);
        List<b3SurfaceMaterial> materials = new ArrayList<>();
        b3CompoundCapsule[] capsules = new b3CompoundCapsule[def.capsuleCount];
        b3CompoundHull[] hulls = new b3CompoundHull[def.hullCount];
        b3CompoundMesh[] meshes = new b3CompoundMesh[def.meshCount];
        b3CompoundSphere[] spheres = new b3CompoundSphere[def.sphereCount];
        List<b3HullData> sharedHulls = new ArrayList<>();
        List<b3MeshData> sharedMeshes = new ArrayList<>();
        int childIndex = 0;

        for (int i = 0; i < def.capsuleCount; ++i) {
            b3CompoundCapsuleDef source = def.capsules[i];
            b3CompoundCapsule instance = new b3CompoundCapsule();
            instance.capsule = copyCapsule(source.capsule);
            instance.materialIndex = materialIndex(materials, source.material);
            capsules[i] = instance;
            b3DynamicTree_CreateProxy(tree, b3ComputeCapsuleAABB(source.capsule, b3Transform_identity),
                    -1L, childIndex++);
        }
        for (int i = 0; i < def.hullCount; ++i) {
            b3CompoundHullDef source = def.hulls[i];
            int sharedIndex = findHull(sharedHulls, source.hull, currentFormat);
            if (sharedIndex < 0) {
                sharedIndex = sharedHulls.size();
                sharedHulls.add(new b3HullData(source.hull));
            }
            b3CompoundHull instance = new b3CompoundHull();
            instance.hull = sharedHulls.get(sharedIndex);
            instance.transform = source.transform.copy();
            instance.materialIndex = materialIndex(materials, source.material);
            hulls[i] = instance;
            b3DynamicTree_CreateProxy(tree, b3ComputeHullAABB(source.hull, source.transform),
                    -1L, childIndex++);
        }
        for (int i = 0; i < def.meshCount; ++i) {
            b3CompoundMeshDef source = def.meshes[i];
            if (source.materialCount <= 0
                    || source.materialCount > (currentFormat ? 256 : B3_MAX_COMPOUND_MESH_MATERIALS)
                    || source.meshData.materialCount != source.materialCount) {
                throw new IllegalArgumentException("compound mesh material count must match its mesh");
            }
            int sharedIndex = findMesh(sharedMeshes, source.meshData, currentFormat);
            if (sharedIndex < 0) {
                sharedIndex = sharedMeshes.size();
                sharedMeshes.add(cloneMesh(source.meshData));
            }
            b3CompoundMesh instance = new b3CompoundMesh();
            instance.meshData = sharedMeshes.get(sharedIndex);
            instance.transform = source.transform.copy();
            instance.scale = source.scale.copy();
            instance.materialCount = source.materialCount;
            instance.materialIndices = new int[Math.max(B3_MAX_COMPOUND_MESH_MATERIALS,
                    source.materialCount)];
            for (int j = 0; j < source.materialCount; ++j) {
                instance.materialIndices[j] = materialIndex(materials, source.materials[j]);
            }
            meshes[i] = instance;
            b3DynamicTree_CreateProxy(tree,
                    b3ComputeMeshAABB(source.meshData, source.transform, source.scale),
                    -1L, childIndex++);
        }
        for (int i = 0; i < def.sphereCount; ++i) {
            b3CompoundSphereDef source = def.spheres[i];
            b3CompoundSphere instance = new b3CompoundSphere();
            instance.sphere = copySphere(source.sphere);
            instance.materialIndex = materialIndex(materials, source.material);
            spheres[i] = instance;
            b3DynamicTree_CreateProxy(tree, b3ComputeSphereAABB(source.sphere, b3Transform_identity),
                    -1L, childIndex++);
        }
        b3DynamicTree_Rebuild(tree, true);
        tree.leafIndices = null;
        tree.leafBoxes = null;
        tree.leafCenters = null;
        tree.binIndices = null;
        tree.rebuildCapacity = 0;
        // The embedded compound tree is immutable; upstream deliberately scrubs allocator state.
        tree.freeList = 0;

        b3CompoundData compound = new b3CompoundData();
        if (currentFormat) {
            compound.tree = tree;
            compound.materials = materials.toArray(new b3SurfaceMaterial[0]);
            compound.materialCount = materials.size();
            compound.capsules = capsules;
            compound.capsuleCount = capsules.length;
            compound.hulls = hulls;
            compound.hullCount = hulls.length;
            compound.meshes = meshes;
            compound.meshCount = meshes.length;
            compound.spheres = spheres;
            compound.sphereCount = spheres.length;
            // The baseline blob omits adjacency. Retain owned copies so a later
            // 9.11 capture or a world with ghost filtering has the original edges.
            b3CompoundData result = B3CompoundFormat.read(B3CompoundFormat.write(compound));
            for (int i = 0; i < result.meshCount; ++i) {
                b3MeshData original = def.meshes[i].meshData;
                b3MeshData child = result.meshes[i].meshData;
                if (original.edgeAngles != null && child.edgeAngles == null) {
                    child.edgeAngles = original.edgeAngles.clone();
                    child.vertexFlags = original.vertexFlags.clone();
                    child.ringStarts = original.ringStarts.clone();
                    child.ringEntries = original.ringEntries.clone();
                }
            }
            return result;
        }
        compound.version = B3_COMPOUND_VERSION;
        compound.nodeOffset = 144;
        int byteCount = compound.nodeOffset + tree.nodeCapacity * 48;
        compound.materialOffset = byteCount;
        compound.materialCount = materials.size();
        byteCount += materials.size() * 40;
        compound.capsuleOffset = byteCount;
        compound.capsuleCount = capsules.length;
        byteCount += capsules.length * 32;
        compound.hullOffset = byteCount;
        compound.hullCount = hulls.length;
        compound.sharedHullCount = sharedHulls.size();
        byteCount += hulls.length * 36;
        for (b3HullData hull : sharedHulls) {
            byteCount += hull.byteCount;
        }
        compound.meshOffset = byteCount;
        compound.meshCount = meshes.length;
        compound.sharedMeshCount = sharedMeshes.size();
        byteCount += meshes.length * 60;
        for (b3MeshData mesh : sharedMeshes) {
            byteCount += mesh.byteCount;
        }
        compound.sphereOffset = byteCount;
        compound.sphereCount = spheres.length;
        byteCount += spheres.length * 20;
        compound.byteCount = byteCount;
        compound.tree = tree;
        compound.materials = materials.toArray(new b3SurfaceMaterial[0]);
        compound.capsules = capsules;
        compound.hulls = hulls;
        compound.meshes = meshes;
        compound.spheres = spheres;
        return compound;
    }

    static b3CompoundCapsule getCapsule(b3CompoundData compound, int index) {
        if (index < 0 || index >= compound.capsuleCount) {
            throw new IllegalArgumentException("invalid capsule index");
        }
        b3CompoundCapsule source = compound.capsules[index];
        b3CompoundCapsule result = new b3CompoundCapsule();
        result.capsule = copyCapsule(source.capsule);
        result.materialIndex = source.materialIndex;
        result.padding = source.padding;
        return result;
    }

    static b3CompoundHull getHull(b3CompoundData compound, int index) {
        if (index < 0 || index >= compound.hullCount) {
            throw new IllegalArgumentException("invalid hull index");
        }
        b3CompoundHull source = compound.hulls[index];
        b3CompoundHull result = new b3CompoundHull();
        result.hull = source.hull;
        result.transform = source.transform.copy();
        result.materialIndex = source.materialIndex;
        result.padding = source.padding;
        return result;
    }

    static b3CompoundMesh getMesh(b3CompoundData compound, int index) {
        if (index < 0 || index >= compound.meshCount) {
            throw new IllegalArgumentException("invalid mesh index");
        }
        b3CompoundMesh source = compound.meshes[index];
        b3CompoundMesh result = new b3CompoundMesh();
        result.meshData = source.meshData;
        result.transform = source.transform.copy();
        result.scale = source.scale.copy();
        result.materialIndices = source.materialIndices.clone();
        result.materialCount = source.materialCount;
        return result;
    }

    static b3CompoundSphere getSphere(b3CompoundData compound, int index) {
        if (index < 0 || index >= compound.sphereCount) {
            throw new IllegalArgumentException("invalid sphere index");
        }
        b3CompoundSphere source = compound.spheres[index];
        b3CompoundSphere result = new b3CompoundSphere();
        result.sphere = copySphere(source.sphere);
        result.materialIndex = source.materialIndex;
        result.padding = source.padding;
        return result;
    }

    static b3ChildShape getChild(b3CompoundData compound, int childIndex) {
        b3ChildShape child = new b3ChildShape();
        child.materialCount = 1;
        if (childIndex >= 0 && childIndex < compound.capsuleCount) {
            b3CompoundCapsule capsule = compound.capsules[childIndex];
            child.capsule = copyCapsule(capsule.capsule);
            child.transform = b3Transform_identity.copy();
            child.materialIndices[0] = capsule.materialIndex;
            child.type = b3_capsuleShape;
            return child;
        }
        childIndex -= compound.capsuleCount;
        if (childIndex >= 0 && childIndex < compound.hullCount) {
            b3CompoundHull hull = compound.hulls[childIndex];
            child.hull = hull.hull;
            child.transform = hull.transform.copy();
            child.materialIndices[0] = hull.materialIndex;
            child.type = b3_hullShape;
            return child;
        }
        childIndex -= compound.hullCount;
        if (childIndex >= 0 && childIndex < compound.meshCount) {
            b3CompoundMesh mesh = compound.meshes[childIndex];
            child.mesh = new b3Mesh(mesh.meshData, mesh.scale);
            child.transform = mesh.transform.copy();
            child.materialIndices = mesh.materialIndices.clone();
            child.materialCount = mesh.materialCount;
            child.type = b3_meshShape;
            return child;
        }
        childIndex -= compound.meshCount;
        if (childIndex < 0 || childIndex >= compound.sphereCount) {
            throw new IllegalArgumentException("invalid compound child index");
        }
        b3CompoundSphere sphere = compound.spheres[childIndex];
        child.sphere = copySphere(sphere.sphere);
        child.transform = b3Transform_identity.copy();
        child.materialIndices[0] = sphere.materialIndex;
        child.type = b3_sphereShape;
        return child;
    }

    static boolean overlapCompound(b3CompoundData shape, b3Transform shapeTransform, b3ShapeProxy proxy) {
        if (proxy == null || proxy.count <= 0 || proxy.count > B3_MAX_SHAPE_CAST_POINTS
                || proxy.points == null || proxy.count > proxy.points.length) {
            throw new IllegalArgumentException("invalid overlap proxy");
        }
        b3Vec3[] localPoints = new b3Vec3[proxy.count];
        b3Transform inverse = b3InvertTransform(shapeTransform);
        b3Matrix3 rotation = b3MakeMatrixFromQuat(inverse.q);
        for (int i = 0; i < proxy.count; ++i) {
            localPoints[i] = b3Add(b3MulMV(rotation, proxy.points[i]), inverse.p);
        }
        b3ShapeProxy localProxy = new b3ShapeProxy(localPoints, proxy.count, proxy.radius);
        boolean[] overlap = { false };
        b3AABB bounds = b3MakeAABB(localPoints, localProxy.count, localProxy.radius);
        b3DynamicTree_Query(shape.tree, bounds, -1L, false, (int proxyId, long userData, Object context) -> {
            int childIndex = (int) userData;
            b3ChildShape child = getChild(shape, childIndex);
            b3Transform transform = child.transform;
            boolean hit;
            switch (child.type) {
                case b3_capsuleShape:
                    hit = b3OverlapCapsule(child.capsule, transform, localProxy);
                    break;
                case b3_hullShape:
                    hit = b3OverlapHull(child.hull, transform, localProxy);
                    break;
                case b3_meshShape:
                    hit = b3OverlapMesh(child.mesh, transform, localProxy);
                    break;
                case b3_sphereShape:
                    hit = b3OverlapSphere(child.sphere, transform, localProxy);
                    break;
                default:
                    throw new IllegalStateException("invalid compound child type");
            }
            if (hit) {
                overlap[0] = true;
            }
            return !hit;
        }, null);
        return overlap[0];
    }

    static b3CastOutput rayCastCompound(b3CompoundData shape, b3RayCastInput input) {
        b3CastOutput[] result = { new b3CastOutput() };
        b3DynamicTree_RayCast(shape.tree, input, -1L, false,
                (b3RayCastInput treeInput, int proxyId, long userData, Object context) -> {
                    int childIndex = (int) userData;
                    b3ChildShape child = getChild(shape, childIndex);
                    b3RayCastInput local = new b3RayCastInput(
                            b3InvTransformPoint(child.transform, treeInput.origin),
                            b3InvRotateVector(child.transform.q, treeInput.translation),
                            treeInput.maxFraction);
                    b3CastOutput output;
                    switch (child.type) {
                        case b3_capsuleShape:
                            output = b3RayCastCapsule(child.capsule, local);
                            output.materialIndex = child.materialIndices[0];
                            break;
                        case b3_hullShape:
                            output = b3RayCastHull(child.hull, local);
                            output.materialIndex = child.materialIndices[0];
                            break;
                        case b3_meshShape:
                            output = b3RayCastMesh(child.mesh, local);
                            output.materialIndex = child.materialIndices[b3MinInt(output.materialIndex,
                                    B3_MAX_COMPOUND_MESH_MATERIALS - 1)];
                            break;
                        case b3_sphereShape:
                            output = b3RayCastSphere(child.sphere, local);
                            output.materialIndex = child.materialIndices[0];
                            break;
                        default:
                            throw new IllegalStateException("invalid compound child type");
                    }
                    if (output.hit) {
                        output.point = b3TransformPoint(child.transform, output.point);
                        output.normal = b3RotateVector(child.transform.q, output.normal);
                        output.childIndex = childIndex;
                        result[0] = output;
                        return output.fraction;
                    }
                    return treeInput.maxFraction;
                }, null);
        return result[0];
    }

    static b3CastOutput shapeCastCompound(b3CompoundData shape, b3ShapeCastInput input) {
        b3CastOutput[] result = { new b3CastOutput() };
        if (input.proxy == null || input.proxy.count == 0) {
            return result[0];
        }
        b3AABB box = b3MakeAABB(input.proxy.points, input.proxy.count, input.proxy.radius);
        b3BoxCastInput treeInput = new b3BoxCastInput(box, input.translation, input.maxFraction);
        b3DynamicTree_BoxCast(shape.tree, treeInput, -1L, false,
                (b3BoxCastInput castInput, int proxyId, long userData, Object context) -> {
                    int childIndex = (int) userData;
                    b3ChildShape child = getChild(shape, childIndex);
                    int count = b3MinInt(input.proxy.count, B3_MAX_SHAPE_CAST_POINTS);
                    b3Vec3[] localPoints = new b3Vec3[count];
                    b3Transform inverse = b3InvertTransform(child.transform);
                    b3Matrix3 rotation = b3MakeMatrixFromQuat(inverse.q);
                    for (int i = 0; i < count; ++i) {
                        localPoints[i] = b3Add(b3MulMV(rotation, input.proxy.points[i]), inverse.p);
                    }
                    b3ShapeCastInput local = new b3ShapeCastInput();
                    local.proxy = new b3ShapeProxy(localPoints, count, input.proxy.radius);
                    local.translation = b3MulMV(rotation, input.translation);
                    local.maxFraction = castInput.maxFraction;
                    local.canEncroach = input.canEncroach;
                    b3CastOutput output;
                    switch (child.type) {
                        case b3_capsuleShape:
                            output = b3ShapeCastCapsule(child.capsule, local);
                            output.materialIndex = child.materialIndices[0];
                            break;
                        case b3_hullShape:
                            output = b3ShapeCastHull(child.hull, local);
                            output.materialIndex = child.materialIndices[0];
                            break;
                        case b3_meshShape:
                            output = b3ShapeCastMesh(child.mesh, local);
                            output.materialIndex = child.materialIndices[b3MinInt(output.materialIndex,
                                    B3_MAX_COMPOUND_MESH_MATERIALS - 1)];
                            break;
                        case b3_sphereShape:
                            output = b3ShapeCastSphere(child.sphere, local);
                            output.materialIndex = child.materialIndices[0];
                            break;
                        default:
                            throw new IllegalStateException("invalid compound child type");
                    }
                    if (output.hit) {
                        output.point = b3TransformPoint(child.transform, output.point);
                        output.normal = b3RotateVector(child.transform.q, output.normal);
                        output.childIndex = childIndex;
                        result[0] = output;
                        return output.fraction;
                    }
                    return castInput.maxFraction;
                }, null);
        return result[0];
    }

    static void queryCompound(b3CompoundData compound, b3AABB aabb, b3CompoundQueryFcn callback,
            Object context) {
        if (callback == null) {
            throw new IllegalArgumentException("compound query callback is required");
        }
        b3DynamicTree_Query(compound.tree, aabb, -1L, false,
                (int proxyId, long userData, Object treeContext) -> callback.invoke(compound, (int) userData,
                        context),
                null);
    }

    static int collideMoverAndCompound(b3PlaneResult[] planes, int capacity,
            b3CompoundData shape, b3Capsule mover) {
        if (capacity <= 0) {
            return 0;
        }
        if (planes == null || capacity > planes.length) {
            throw new IllegalArgumentException("invalid plane output");
        }
        int[] planeCount = { 0 };
        b3Vec3 radius = new b3Vec3(mover.radius, mover.radius, mover.radius);
        b3AABB bounds = new b3AABB(
                b3Sub(b3Min(mover.center1, mover.center2), radius),
                b3Add(b3Max(mover.center1, mover.center2), radius));
        b3DynamicTree_Query(shape.tree, bounds, -1L, false, (int proxyId, long userData, Object context) -> {
            int childIndex = (int) userData;
            b3ChildShape child = getChild(shape, childIndex);
            b3Capsule localMover = new b3Capsule(
                    b3InvTransformPoint(child.transform, mover.center1),
                    b3InvTransformPoint(child.transform, mover.center2), mover.radius);
            int remaining = capacity - planeCount[0];
            b3PlaneResult[] local = new b3PlaneResult[remaining];
            int count;
            switch (child.type) {
                case b3_capsuleShape:
                    local[0] = new b3PlaneResult();
                    count = b3CollideMoverAndCapsule(local[0], child.capsule, localMover);
                    break;
                case b3_hullShape:
                    local[0] = new b3PlaneResult();
                    count = b3CollideMoverAndHull(local[0], child.hull, localMover);
                    break;
                case b3_meshShape:
                    count = b3CollideMoverAndMesh(local, remaining, child.mesh, localMover);
                    break;
                case b3_sphereShape:
                    local[0] = new b3PlaneResult();
                    count = b3CollideMoverAndSphere(local[0], child.sphere, localMover);
                    break;
                default:
                    throw new IllegalStateException("invalid compound child type");
            }
            for (int i = 0; i < count; ++i) {
                local[i].plane.normal = b3RotateVector(child.transform.q, local[i].plane.normal);
                local[i].point = b3TransformPoint(child.transform, local[i].point);
                local[i].childIndex = childIndex;
                local[i].materialIndex = child.materialIndices[local[i].materialIndex];
                planes[planeCount[0] + i] = local[i];
            }
            planeCount[0] += count;
            return planeCount[0] < capacity;
        }, null);
        return planeCount[0];
    }

    static byte[] convertToBytes(b3CompoundData compound) {
        return serialize(compound, true);
    }

    static byte[] serialize(b3CompoundData compound) {
        return serialize(compound, false);
    }

    private static byte[] serialize(b3CompoundData compound, boolean invalidate) {
        if (compound != null && (compound.version == B3CompoundFormat.VERSION
                || compound.version == B3CompoundFormat.CURRENT)) {
            byte[] bytes = B3CompoundFormat.write(compound);
            if (invalidate) {
                compound.tree.nodes = new b3TreeNode[0];
            }
            return bytes;
        }
        if (compound == null || compound.version != B3_COMPOUND_VERSION || compound.tree == null
                || compound.byteCount < 144) {
            throw new IllegalArgumentException("invalid compound");
        }
        ByteBuffer bytes = ByteBuffer.allocate(compound.byteCount).order(ByteOrder.LITTLE_ENDIAN);
        bytes.putLong(0, compound.version);
        bytes.putInt(8, compound.byteCount);
        bytes.putInt(12, compound.nodeOffset);
        putTree(bytes, 16, compound.tree, compound.nodeOffset);
        bytes.putInt(96, compound.materialOffset);
        bytes.putInt(100, compound.materialCount);
        bytes.putInt(104, compound.capsuleOffset);
        bytes.putInt(108, compound.capsuleCount);
        bytes.putInt(112, compound.hullOffset);
        bytes.putInt(116, compound.hullCount);
        bytes.putInt(120, compound.sharedHullCount);
        bytes.putInt(124, compound.meshOffset);
        bytes.putInt(128, compound.meshCount);
        bytes.putInt(132, compound.sharedMeshCount);
        bytes.putInt(136, compound.sphereOffset);
        bytes.putInt(140, compound.sphereCount);
        for (int i = 0; i < compound.materialCount; ++i) {
            putMaterial(bytes, compound.materialOffset + 40 * i, compound.materials[i]);
        }
        for (int i = 0; i < compound.capsuleCount; ++i) {
            int offset = compound.capsuleOffset + 32 * i;
            b3CompoundCapsule capsule = compound.capsules[i];
            putVec(bytes, offset, capsule.capsule.center1);
            putVec(bytes, offset + 12, capsule.capsule.center2);
            bytes.putFloat(offset + 24, capsule.capsule.radius);
            bytes.putInt(offset + 28, capsule.materialIndex);
        }
        IdentityHashMap<b3HullData, Integer> hullOffsets = new IdentityHashMap<>();
        int hullBlobOffset = compound.hullOffset + 36 * compound.hullCount;
        for (b3CompoundHull hull : compound.hulls) {
            if (!hullOffsets.containsKey(hull.hull)) {
                hullOffsets.put(hull.hull, hullBlobOffset);
                hullBlobOffset += hull.hull.byteCount;
            }
        }
        for (int i = 0; i < compound.hullCount; ++i) {
            int offset = compound.hullOffset + 36 * i;
            b3CompoundHull hull = compound.hulls[i];
            putTransform(bytes, offset, hull.transform);
            bytes.putInt(offset + 28, hullOffsets.get(hull.hull));
            bytes.putInt(offset + 32, hull.materialIndex);
        }
        for (Map.Entry<b3HullData, Integer> entry : hullOffsets.entrySet()) {
            byte[] hullBytes = B3.b3SerializeHull(entry.getKey(), false);
            putBytes(bytes, entry.getValue(), hullBytes);
        }
        IdentityHashMap<b3MeshData, Integer> meshOffsets = new IdentityHashMap<>();
        int meshBlobOffset = compound.meshOffset + 60 * compound.meshCount;
        for (b3CompoundMesh mesh : compound.meshes) {
            if (!meshOffsets.containsKey(mesh.meshData)) {
                meshOffsets.put(mesh.meshData, meshBlobOffset);
                meshBlobOffset += mesh.meshData.byteCount;
            }
        }
        for (int i = 0; i < compound.meshCount; ++i) {
            int offset = compound.meshOffset + 60 * i;
            b3CompoundMesh mesh = compound.meshes[i];
            putTransform(bytes, offset, mesh.transform);
            putVec(bytes, offset + 28, mesh.scale);
            bytes.putInt(offset + 40, meshOffsets.get(mesh.meshData));
            for (int j = 0; j < B3_MAX_COMPOUND_MESH_MATERIALS; ++j) {
                bytes.putInt(offset + 44 + 4 * j, mesh.materialIndices[j]);
            }
        }
        for (Map.Entry<b3MeshData, Integer> entry : meshOffsets.entrySet()) {
            putBytes(bytes, entry.getValue(), B3MeshPort.serialize(entry.getKey(), false));
        }
        for (int i = 0; i < compound.sphereCount; ++i) {
            int offset = compound.sphereOffset + 20 * i;
            b3CompoundSphere sphere = compound.spheres[i];
            putVec(bytes, offset, sphere.sphere.center);
            bytes.putFloat(offset + 12, sphere.sphere.radius);
            bytes.putInt(offset + 16, sphere.materialIndex);
        }
        if (invalidate) {
            // Match upstream: converting nullifies the embedded tree pointer and makes this object unusable.
            compound.tree.nodes = new b3TreeNode[0];
        }
        return bytes.array();
    }

    static b3CompoundData convertFromBytes(byte[] raw, int byteCount) {
        if (raw == null || byteCount != raw.length || byteCount < B3CompoundFormat.HEADER_BYTES) {
            return null;
        }
        long version = ByteBuffer.wrap(raw).order(ByteOrder.LITTLE_ENDIAN).getLong(0);
        if (version == B3CompoundFormat.VERSION || version == B3CompoundFormat.CURRENT) {
            try {
                return B3CompoundFormat.read(raw);
            } catch (IllegalArgumentException error) {
                return null;
            }
        }
        if (byteCount < 144) {
            return null;
        }
        try {
            ByteBuffer bytes = ByteBuffer.wrap(raw).order(ByteOrder.LITTLE_ENDIAN);
            if (bytes.getLong(0) != B3_COMPOUND_VERSION || bytes.getInt(8) != byteCount) {
                return null;
            }
            int nodeOffset = bytes.getInt(12);
            if (nodeOffset <= 0) {
                return null;
            }
            b3CompoundData compound = new b3CompoundData();
            compound.version = bytes.getLong(0);
            compound.byteCount = byteCount;
            compound.nodeOffset = nodeOffset;
            compound.tree = getTree(bytes, 16, nodeOffset, byteCount);
            if (compound.tree == null) {
                return null;
            }
            compound.materialOffset = bytes.getInt(96);
            compound.materialCount = bytes.getInt(100);
            compound.capsuleOffset = bytes.getInt(104);
            compound.capsuleCount = bytes.getInt(108);
            compound.hullOffset = bytes.getInt(112);
            compound.hullCount = bytes.getInt(116);
            compound.sharedHullCount = bytes.getInt(120);
            compound.meshOffset = bytes.getInt(124);
            compound.meshCount = bytes.getInt(128);
            compound.sharedMeshCount = bytes.getInt(132);
            compound.sphereOffset = bytes.getInt(136);
            compound.sphereCount = bytes.getInt(140);
            requireRange(compound.materialOffset, 40, compound.materialCount, byteCount);
            requireRange(compound.capsuleOffset, 32, compound.capsuleCount, byteCount);
            requireRange(compound.hullOffset, 36, compound.hullCount, byteCount);
            requireRange(compound.meshOffset, 60, compound.meshCount, byteCount);
            requireRange(compound.sphereOffset, 20, compound.sphereCount, byteCount);
            compound.materials = new b3SurfaceMaterial[compound.materialCount];
            for (int i = 0; i < compound.materialCount; ++i) {
                compound.materials[i] = getMaterial(bytes, compound.materialOffset + 40 * i);
            }
            compound.capsules = new b3CompoundCapsule[compound.capsuleCount];
            for (int i = 0; i < compound.capsuleCount; ++i) {
                int offset = compound.capsuleOffset + 32 * i;
                b3CompoundCapsule capsule = new b3CompoundCapsule();
                capsule.capsule = new b3Capsule(getVec(bytes, offset), getVec(bytes, offset + 12),
                        bytes.getFloat(offset + 24));
                capsule.materialIndex = bytes.getInt(offset + 28);
                compound.capsules[i] = capsule;
            }
            Map<Integer, b3HullData> hulls = new HashMap<>();
            compound.hulls = new b3CompoundHull[compound.hullCount];
            for (int i = 0; i < compound.hullCount; ++i) {
                int offset = compound.hullOffset + 36 * i;
                int dataOffset = bytes.getInt(offset + 28);
                b3HullData hullData = hulls.get(dataOffset);
                if (hullData == null) {
                    hullData = getHullData(bytes, dataOffset, byteCount);
                    hulls.put(dataOffset, hullData);
                }
                b3CompoundHull hull = new b3CompoundHull();
                hull.hull = hullData;
                hull.transform = getTransform(bytes, offset);
                hull.materialIndex = bytes.getInt(offset + 32);
                compound.hulls[i] = hull;
            }
            Map<Integer, b3MeshData> meshes = new HashMap<>();
            compound.meshes = new b3CompoundMesh[compound.meshCount];
            for (int i = 0; i < compound.meshCount; ++i) {
                int offset = compound.meshOffset + 60 * i;
                int dataOffset = bytes.getInt(offset + 40);
                b3MeshData meshData = meshes.get(dataOffset);
                if (meshData == null) {
                    meshData = getMeshData(bytes, dataOffset, byteCount);
                    meshes.put(dataOffset, meshData);
                }
                b3CompoundMesh mesh = new b3CompoundMesh();
                mesh.meshData = meshData;
                mesh.transform = getTransform(bytes, offset);
                mesh.scale = getVec(bytes, offset + 28);
                for (int j = 0; j < B3_MAX_COMPOUND_MESH_MATERIALS; ++j) {
                    mesh.materialIndices[j] = bytes.getInt(offset + 44 + 4 * j);
                }
                compound.meshes[i] = mesh;
            }
            compound.spheres = new b3CompoundSphere[compound.sphereCount];
            for (int i = 0; i < compound.sphereCount; ++i) {
                int offset = compound.sphereOffset + 20 * i;
                b3CompoundSphere sphere = new b3CompoundSphere();
                sphere.sphere = new b3Sphere(getVec(bytes, offset), bytes.getFloat(offset + 12));
                sphere.materialIndex = bytes.getInt(offset + 16);
                compound.spheres[i] = sphere;
            }
            return compound;
        } catch (RuntimeException ignored) {
            return null;
        }
    }

    private static void putTree(ByteBuffer bytes, int offset, b3DynamicTree tree, int nodeOffset) {
        bytes.putLong(offset, tree.version);
        bytes.putLong(offset + 8, 0L);
        bytes.putInt(offset + 16, tree.root);
        bytes.putInt(offset + 20, tree.nodeCount);
        bytes.putInt(offset + 24, tree.nodeCapacity);
        bytes.putInt(offset + 28, tree.proxyCount);
        bytes.putInt(offset + 32, tree.freeList);
        bytes.putLong(offset + 40, 0L);
        bytes.putLong(offset + 48, 0L);
        bytes.putLong(offset + 56, 0L);
        bytes.putLong(offset + 64, 0L);
        bytes.putInt(offset + 72, 0);
        for (int i = 0; i < tree.nodeCapacity; ++i) {
            b3TreeNode node = tree.nodes[i];
            int nodePosition = nodeOffset + 48 * i;
            putVec(bytes, nodePosition, node.aabb.lowerBound);
            putVec(bytes, nodePosition + 12, node.aabb.upperBound);
            bytes.putLong(nodePosition + 24, node.categoryBits);
            long union = node.isAllocated()
                    ? (node.isLeaf() ? node.userData : packChildren(node.child1, node.child2))
                    : node.unionData;
            bytes.putLong(nodePosition + 32, union);
            bytes.putInt(nodePosition + 40, node.isAllocated() ? node.parent : node.next);
            bytes.putShort(nodePosition + 44, (short) node.height);
            bytes.putShort(nodePosition + 46, (short) node.flags);
        }
    }

    private static b3DynamicTree getTree(ByteBuffer bytes, int offset, int nodeOffset, int limit) {
        if (bytes.getLong(offset) != B3_DYNAMIC_TREE_VERSION) {
            return null;
        }
        int capacity = bytes.getInt(offset + 24);
        requireRange(nodeOffset, 48, capacity, limit);
        b3DynamicTree tree = new b3DynamicTree();
        tree.version = bytes.getLong(offset);
        tree.root = bytes.getInt(offset + 16);
        tree.nodeCount = bytes.getInt(offset + 20);
        tree.nodeCapacity = capacity;
        tree.proxyCount = bytes.getInt(offset + 28);
        tree.freeList = bytes.getInt(offset + 32);
        tree.nodes = new b3TreeNode[capacity];
        for (int i = 0; i < capacity; ++i) {
            int position = nodeOffset + 48 * i;
            b3TreeNode node = new b3TreeNode();
            node.aabb = new b3AABB(getVec(bytes, position), getVec(bytes, position + 12));
            node.categoryBits = bytes.getLong(position + 24);
            node.unionData = bytes.getLong(position + 32);
            int parentOrNext = bytes.getInt(position + 40);
            node.height = Short.toUnsignedInt(bytes.getShort(position + 44));
            node.flags = Short.toUnsignedInt(bytes.getShort(position + 46));
            if (node.isAllocated()) {
                node.parent = parentOrNext;
                if (node.isLeaf()) {
                    node.userData = node.unionData;
                } else {
                    node.setChildren((int) node.unionData, (int) (node.unionData >>> 32));
                }
            } else {
                node.next = parentOrNext;
            }
            tree.nodes[i] = node;
        }
        return tree;
    }

    private static b3HullData getHullData(ByteBuffer bytes, int offset, int limit) {
        requireRange(offset, 1, 136, limit);
        if (bytes.getLong(offset) != B3_HULL_VERSION) {
            throw new IllegalArgumentException("invalid hull version");
        }
        int byteCount = bytes.getInt(offset + 8);
        requireRange(offset, 1, byteCount, limit);
        b3HullData hull = new b3HullData();
        hull.version = bytes.getLong(offset);
        hull.byteCount = byteCount;
        hull.hash = Integer.toUnsignedLong(bytes.getInt(offset + 12));
        hull.aabb = new b3AABB(getVec(bytes, offset + 16), getVec(bytes, offset + 28));
        hull.surfaceArea = bytes.getFloat(offset + 40);
        hull.volume = bytes.getFloat(offset + 44);
        hull.innerRadius = bytes.getFloat(offset + 48);
        hull.center = getVec(bytes, offset + 52);
        hull.centralInertia = new b3Matrix3(getVec(bytes, offset + 64),
                getVec(bytes, offset + 76), getVec(bytes, offset + 88));
        hull.vertexCount = bytes.getInt(offset + 100);
        hull.vertexOffset = bytes.getInt(offset + 104);
        hull.pointOffset = bytes.getInt(offset + 108);
        hull.edgeCount = bytes.getInt(offset + 112);
        hull.edgeOffset = bytes.getInt(offset + 116);
        hull.faceCount = bytes.getInt(offset + 120);
        hull.faceOffset = bytes.getInt(offset + 124);
        hull.planeOffset = bytes.getInt(offset + 128);
        hull.padding = bytes.getInt(offset + 132);
        requireRelativeRange(hull.vertexOffset, 1, hull.vertexCount, byteCount);
        requireRelativeRange(hull.pointOffset, 12, hull.vertexCount, byteCount);
        requireRelativeRange(hull.edgeOffset, 4, hull.edgeCount, byteCount);
        requireRelativeRange(hull.faceOffset, 1, hull.faceCount, byteCount);
        requireRelativeRange(hull.planeOffset, 16, hull.faceCount, byteCount);
        hull.vertices = new b3HullVertex[hull.vertexCount];
        hull.points = new b3Vec3[hull.vertexCount];
        for (int i = 0; i < hull.vertexCount; ++i) {
            hull.vertices[i] = new b3HullVertex(
                    Byte.toUnsignedInt(bytes.get(offset + hull.vertexOffset + i)));
            hull.points[i] = getVec(bytes, offset + hull.pointOffset + 12 * i);
        }
        hull.edges = new b3HullHalfEdge[hull.edgeCount];
        for (int i = 0; i < hull.edgeCount; ++i) {
            int position = offset + hull.edgeOffset + 4 * i;
            hull.edges[i] = new b3HullHalfEdge(Byte.toUnsignedInt(bytes.get(position)),
                    Byte.toUnsignedInt(bytes.get(position + 1)), Byte.toUnsignedInt(bytes.get(position + 2)),
                    Byte.toUnsignedInt(bytes.get(position + 3)));
        }
        hull.faces = new b3HullFace[hull.faceCount];
        hull.planes = new b3Plane[hull.faceCount];
        for (int i = 0; i < hull.faceCount; ++i) {
            hull.faces[i] = new b3HullFace(Byte.toUnsignedInt(bytes.get(offset + hull.faceOffset + i)));
            int position = offset + hull.planeOffset + 16 * i;
            hull.planes[i] = new b3Plane(getVec(bytes, position), bytes.getFloat(position + 12));
        }
        return hull;
    }

    static b3HullData convertHullFromBytes(byte[] raw) {
        if (raw == null) {
            return null;
        }
        try {
            return B3HullFormat.read(raw);
        } catch (IllegalArgumentException | IndexOutOfBoundsException failure) {
            return null;
        }
    }

    private static b3MeshData getMeshData(ByteBuffer bytes, int offset, int limit) {
        requireRange(offset, 1, 88, limit);
        if (bytes.getLong(offset) != B3_MESH_VERSION) {
            throw new IllegalArgumentException("invalid mesh version");
        }
        int byteCount = bytes.getInt(offset + 8);
        requireRange(offset, 1, byteCount, limit);
        b3MeshData mesh = new b3MeshData();
        mesh.version = bytes.getLong(offset);
        mesh.byteCount = byteCount;
        mesh.hash = Integer.toUnsignedLong(bytes.getInt(offset + 12));
        mesh.bounds = new b3AABB(getVec(bytes, offset + 16), getVec(bytes, offset + 28));
        mesh.surfaceArea = bytes.getFloat(offset + 40);
        mesh.treeHeight = bytes.getInt(offset + 44);
        mesh.degenerateCount = bytes.getInt(offset + 48);
        mesh.nodeOffset = bytes.getInt(offset + 52);
        mesh.nodeCount = bytes.getInt(offset + 56);
        mesh.vertexOffset = bytes.getInt(offset + 60);
        mesh.vertexCount = bytes.getInt(offset + 64);
        mesh.triangleOffset = bytes.getInt(offset + 68);
        mesh.triangleCount = bytes.getInt(offset + 72);
        mesh.materialOffset = bytes.getInt(offset + 76);
        mesh.materialCount = bytes.getInt(offset + 80);
        mesh.flagsOffset = bytes.getInt(offset + 84);
        requireRelativeRange(mesh.nodeOffset, 32, mesh.nodeCount, byteCount);
        requireRelativeRange(mesh.vertexOffset, 12, mesh.vertexCount, byteCount);
        requireRelativeRange(mesh.triangleOffset, 12, mesh.triangleCount, byteCount);
        requireRelativeRange(mesh.materialOffset, 1, mesh.triangleCount, byteCount);
        requireRelativeRange(mesh.flagsOffset, 1, mesh.triangleCount, byteCount);
        mesh.nodes = new b3MeshNode[mesh.nodeCount];
        for (int i = 0; i < mesh.nodeCount; ++i) {
            int position = offset + mesh.nodeOffset + 32 * i;
            b3MeshNode node = new b3MeshNode();
            node.lowerBound = getVec(bytes, position);
            int data = bytes.getInt(position + 12);
            node.data = data;
            node.upperBound = getVec(bytes, position + 16);
            node.triangleOffset = bytes.getInt(position + 28);
            if ((data & 3) == 3) {
                node.type = 3;
                node.triangleCount = data >>> 2;
            } else {
                node.axis = data & 3;
                node.childOffset = data >>> 2;
            }
            mesh.nodes[i] = node;
        }
        mesh.vertices = new b3Vec3[mesh.vertexCount];
        for (int i = 0; i < mesh.vertexCount; ++i) {
            mesh.vertices[i] = getVec(bytes, offset + mesh.vertexOffset + 12 * i);
        }
        mesh.triangles = new b3MeshTriangle[mesh.triangleCount];
        mesh.materialIndices = new byte[mesh.triangleCount];
        mesh.flags = new byte[mesh.triangleCount];
        for (int i = 0; i < mesh.triangleCount; ++i) {
            int position = offset + mesh.triangleOffset + 12 * i;
            mesh.triangles[i] = new b3MeshTriangle(bytes.getInt(position), bytes.getInt(position + 4),
                    bytes.getInt(position + 8));
            mesh.materialIndices[i] = bytes.get(offset + mesh.materialOffset + i);
            mesh.flags[i] = bytes.get(offset + mesh.flagsOffset + i);
        }
        return mesh;
    }

    static b3MeshData convertMeshFromBytes(byte[] raw) {
        if (raw == null) {
            return null;
        }
        try {
            return B3MeshFormat.read(raw);
        } catch (IllegalArgumentException | IndexOutOfBoundsException failure) {
            return null;
        }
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

    private static b3SurfaceMaterial getMaterial(ByteBuffer bytes, int offset) {
        b3SurfaceMaterial material = new b3SurfaceMaterial();
        material.friction = bytes.getFloat(offset);
        material.restitution = bytes.getFloat(offset + 4);
        material.rollingResistance = bytes.getFloat(offset + 8);
        material.tangentVelocity = getVec(bytes, offset + 12);
        material.userMaterialId = bytes.getLong(offset + 24);
        material.customColor = bytes.getInt(offset + 32);
        material.padding = bytes.getInt(offset + 36);
        return material;
    }

    private static void putTransform(ByteBuffer bytes, int offset, b3Transform transform) {
        putVec(bytes, offset, transform.p);
        putVec(bytes, offset + 12, transform.q.v);
        bytes.putFloat(offset + 24, transform.q.s);
    }

    private static b3Transform getTransform(ByteBuffer bytes, int offset) {
        return new b3Transform(getVec(bytes, offset), new b3Quat(getVec(bytes, offset + 12),
                bytes.getFloat(offset + 24)));
    }

    private static void putVec(ByteBuffer bytes, int offset, b3Vec3 value) {
        bytes.putFloat(offset, value.x);
        bytes.putFloat(offset + 4, value.y);
        bytes.putFloat(offset + 8, value.z);
    }

    private static b3Vec3 getVec(ByteBuffer bytes, int offset) {
        return new b3Vec3(bytes.getFloat(offset), bytes.getFloat(offset + 4), bytes.getFloat(offset + 8));
    }

    private static void putBytes(ByteBuffer bytes, int offset, byte[] source) {
        int position = bytes.position();
        bytes.position(offset);
        bytes.put(source);
        bytes.position(position);
    }

    private static long packChildren(int child1, int child2) {
        return Integer.toUnsignedLong(child1) | Integer.toUnsignedLong(child2) << 32;
    }

    private static void requireRange(int offset, int stride, int count, int limit) {
        if (offset < 0 || stride < 0 || count < 0 || (long) offset + (long) stride * count > limit) {
            throw new IllegalArgumentException("compound blob range is invalid");
        }
    }

    private static void requireRelativeRange(int offset, int stride, int count, int byteCount) {
        requireRange(offset, stride, count, byteCount);
    }

    private static void validateDefinition(b3CompoundDef def) {
        if (def == null || def.capsuleCount < 0 || def.hullCount < 0 || def.meshCount < 0
                || def.sphereCount < 0
                || def.capsuleCount > length(def.capsules) || def.hullCount > length(def.hulls)
                || def.meshCount > length(def.meshes) || def.sphereCount > length(def.spheres)) {
            throw new IllegalArgumentException("invalid compound definition arrays");
        }
        for (int i = 0; i < def.capsuleCount; ++i) {
            if (def.capsules[i] == null || def.capsules[i].material == null) {
                throw new IllegalArgumentException("invalid capsule definition");
            }
        }
        for (int i = 0; i < def.hullCount; ++i) {
            if (def.hulls[i] == null || def.hulls[i].hull == null || def.hulls[i].transform == null
                    || def.hulls[i].material == null) {
                throw new IllegalArgumentException("invalid hull definition");
            }
        }
        for (int i = 0; i < def.meshCount; ++i) {
            if (def.meshes[i] == null || def.meshes[i].meshData == null || def.meshes[i].transform == null
                    || def.meshes[i].scale == null || def.meshes[i].materials == null
                    || def.meshes[i].materialCount > def.meshes[i].materials.length) {
                throw new IllegalArgumentException("invalid mesh definition");
            }
        }
        for (int i = 0; i < def.sphereCount; ++i) {
            if (def.spheres[i] == null || def.spheres[i].material == null) {
                throw new IllegalArgumentException("invalid sphere definition");
            }
        }
    }

    private static int length(Object[] values) {
        return values == null ? 0 : values.length;
    }

    private static int materialIndex(List<b3SurfaceMaterial> materials, b3SurfaceMaterial material) {
        for (int i = 0; i < materials.size(); ++i) {
            if (sameMaterial(materials.get(i), material)) {
                return i;
            }
        }
        materials.add(material.copy());
        return materials.size() - 1;
    }

    private static boolean sameMaterial(b3SurfaceMaterial a, b3SurfaceMaterial b) {
        return bits(a.friction) == bits(b.friction) && bits(a.restitution) == bits(b.restitution)
                && bits(a.rollingResistance) == bits(b.rollingResistance)
                && bits(a.tangentVelocity.x) == bits(b.tangentVelocity.x)
                && bits(a.tangentVelocity.y) == bits(b.tangentVelocity.y)
                && bits(a.tangentVelocity.z) == bits(b.tangentVelocity.z)
                && a.userMaterialId == b.userMaterialId && a.customColor == b.customColor
                && a.padding == b.padding;
    }

    private static int findHull(List<b3HullData> hulls, b3HullData hull, boolean currentFormat) {
        if (currentFormat) {
            byte[] bytes = B3HullFormat.write(hull, false);
            for (int i = 0; i < hulls.size(); i++) {
                if (Arrays.equals(bytes, B3HullFormat.write(hulls.get(i), false))) {
                    return i;
                }
            }
            return -1;
        }
        for (int i = 0; i < hulls.size(); ++i) {
            if (b3CompareHullData(hulls.get(i), hull)) {
                return i;
            }
        }
        return -1;
    }

    private static int findMesh(List<b3MeshData> meshes, b3MeshData mesh, boolean currentFormat) {
        if (currentFormat) {
            byte[] bytes = B3MeshFormat.write(mesh, false);
            for (int i = 0; i < meshes.size(); i++) {
                if (Arrays.equals(bytes, B3MeshFormat.write(meshes.get(i), false))) {
                    return i;
                }
            }
            return -1;
        }
        for (int i = 0; i < meshes.size(); ++i) {
            if (sameMesh(meshes.get(i), mesh)) {
                return i;
            }
        }
        return -1;
    }

    private static boolean sameMesh(b3MeshData a, b3MeshData b) {
        if (a == b) {
            return true;
        }
        if (a == null || b == null || a.version != b.version || a.byteCount != b.byteCount || a.hash != b.hash
                || a.nodeCount != b.nodeCount || a.vertexCount != b.vertexCount
                || a.triangleCount != b.triangleCount
                || !Arrays.equals(a.materialIndices, b.materialIndices) || !Arrays.equals(a.flags, b.flags)) {
            return false;
        }
        for (int i = 0; i < a.nodeCount; ++i) {
            b3MeshNode x = a.nodes[i];
            b3MeshNode y = b.nodes[i];
            if (!sameVec(x.lowerBound, y.lowerBound) || !sameVec(x.upperBound, y.upperBound)
                    || x.axis != y.axis || x.childOffset != y.childOffset || x.type != y.type
                    || x.triangleCount != y.triangleCount || x.triangleOffset != y.triangleOffset) {
                return false;
            }
        }
        for (int i = 0; i < a.vertexCount; ++i) {
            if (!sameVec(a.vertices[i], b.vertices[i])) {
                return false;
            }
        }
        for (int i = 0; i < a.triangleCount; ++i) {
            b3MeshTriangle x = a.triangles[i];
            b3MeshTriangle y = b.triangles[i];
            if (x.index1 != y.index1 || x.index2 != y.index2 || x.index3 != y.index3) {
                return false;
            }
        }
        return true;
    }

    private static b3MeshData cloneMesh(b3MeshData source) {
        b3MeshData result = new b3MeshData();
        result.version = source.version;
        result.byteCount = source.byteCount;
        result.hash = source.hash;
        result.bounds = source.bounds.copy();
        result.surfaceArea = source.surfaceArea;
        result.treeHeight = source.treeHeight;
        result.degenerateCount = source.degenerateCount;
        result.nodeOffset = source.nodeOffset;
        result.nodeCount = source.nodeCount;
        result.vertexOffset = source.vertexOffset;
        result.vertexCount = source.vertexCount;
        result.triangleOffset = source.triangleOffset;
        result.triangleCount = source.triangleCount;
        result.materialOffset = source.materialOffset;
        result.materialCount = source.materialCount;
        result.flagsOffset = source.flagsOffset;
        result.nodes = new b3MeshNode[source.nodeCount];
        for (int i = 0; i < source.nodeCount; ++i) {
            b3MeshNode s = source.nodes[i];
            b3MeshNode d = new b3MeshNode();
            d.lowerBound = s.lowerBound.copy();
            d.upperBound = s.upperBound.copy();
            d.data = s.data;
            d.axis = s.axis;
            d.childOffset = s.childOffset;
            d.type = s.type;
            d.triangleCount = s.triangleCount;
            d.triangleOffset = s.triangleOffset;
            result.nodes[i] = d;
        }
        result.vertices = new b3Vec3[source.vertexCount];
        for (int i = 0; i < source.vertexCount; ++i) {
            result.vertices[i] = source.vertices[i].copy();
        }
        result.triangles = new b3MeshTriangle[source.triangleCount];
        for (int i = 0; i < source.triangleCount; ++i) {
            b3MeshTriangle t = source.triangles[i];
            result.triangles[i] = new b3MeshTriangle(t.index1, t.index2, t.index3);
        }
        result.materialIndices = Arrays.copyOf(source.materialIndices, source.materialIndices.length);
        result.flags = Arrays.copyOf(source.flags, source.flags.length);
        return result;
    }

    private static b3Capsule copyCapsule(b3Capsule value) {
        return new b3Capsule(value.center1, value.center2, value.radius);
    }

    private static b3Sphere copySphere(b3Sphere value) {
        return new b3Sphere(value.center, value.radius);
    }

    private static boolean sameVec(b3Vec3 a, b3Vec3 b) {
        return bits(a.x) == bits(b.x) && bits(a.y) == bits(b.y) && bits(a.z) == bits(b.z);
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }
}
