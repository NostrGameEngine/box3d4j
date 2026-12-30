package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_MAX_CHILD_SHAPES;
import static org.ngengine.box3d4j.B3.B3_MAX_COMPOUND_MESH_MATERIALS;
import static org.ngengine.box3d4j.B3.B3_MAX_SHAPE_CAST_POINTS;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3CollideMoverAndCapsule;
import static org.ngengine.box3d4j.B3.b3CollideMoverAndHull;
import static org.ngengine.box3d4j.B3.b3CollideMoverAndMesh;
import static org.ngengine.box3d4j.B3.b3CollideMoverAndSphere;
import static org.ngengine.box3d4j.B3.b3DynamicTree_BoxCast;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Query;
import static org.ngengine.box3d4j.B3.b3DynamicTree_RayCast;
import static org.ngengine.box3d4j.B3.b3InvRotateVector;
import static org.ngengine.box3d4j.B3.b3InvTransformPoint;
import static org.ngengine.box3d4j.B3.b3InvertTransform;
import static org.ngengine.box3d4j.B3.b3MakeAABB;
import static org.ngengine.box3d4j.B3.b3MakeMatrixFromQuat;
import static org.ngengine.box3d4j.B3.b3Max;
import static org.ngengine.box3d4j.B3.b3Min;
import static org.ngengine.box3d4j.B3.b3MinInt;
import static org.ngengine.box3d4j.B3.b3MulMV;
import static org.ngengine.box3d4j.B3.b3OverlapCapsule;
import static org.ngengine.box3d4j.B3.b3OverlapHull;
import static org.ngengine.box3d4j.B3.b3OverlapMesh;
import static org.ngengine.box3d4j.B3.b3OverlapSphere;
import static org.ngengine.box3d4j.B3.b3RayCastCapsule;
import static org.ngengine.box3d4j.B3.b3RayCastHull;
import static org.ngengine.box3d4j.B3.b3RayCastMesh;
import static org.ngengine.box3d4j.B3.b3RayCastSphere;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3ShapeCastCapsule;
import static org.ngengine.box3d4j.B3.b3ShapeCastHull;
import static org.ngengine.box3d4j.B3.b3ShapeCastMesh;
import static org.ngengine.box3d4j.B3.b3ShapeCastSphere;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3TransformPoint;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.ngengine.box3d4j.B3.b3_capsuleShape;
import static org.ngengine.box3d4j.B3.b3_hullShape;
import static org.ngengine.box3d4j.B3.b3_meshShape;
import static org.ngengine.box3d4j.B3.b3_sphereShape;

import java.util.ArrayList;
import java.util.List;

/**
 * Direct translation of compound child ownership, sharing, material indexing, and tree construction.
 */
final class B3CompoundPort {
    private B3CompoundPort() {
    }

    static b3CompoundData createCompound(b3CompoundDef def) {
        validateDefinition(def);
        int convexCount = def.capsuleCount + def.hullCount + def.sphereCount;
        int shapeCount = convexCount + def.meshCount;
        if (shapeCount <= 0 || shapeCount >= B3_MAX_CHILD_SHAPES) {
            throw new IllegalArgumentException("compound child count is out of range");
        }
        List<b3SurfaceMaterial> materials = new ArrayList<>();
        b3CompoundCapsule[] capsules = new b3CompoundCapsule[def.capsuleCount];
        b3CompoundHull[] hulls = new b3CompoundHull[def.hullCount];
        b3CompoundMesh[] meshes = new b3CompoundMesh[def.meshCount];
        b3CompoundSphere[] spheres = new b3CompoundSphere[def.sphereCount];

        for (int i = 0; i < def.capsuleCount; ++i) {
            b3CompoundCapsuleDef source = def.capsules[i];
            b3CompoundCapsule instance = new b3CompoundCapsule();
            instance.capsule = copyCapsule(source.capsule);
            instance.materialIndex = materialIndex(materials, source.material);
            capsules[i] = instance;
        }
        for (int i = 0; i < def.hullCount; ++i) {
            b3CompoundHullDef source = def.hulls[i];
            b3CompoundHull instance = new b3CompoundHull();
            instance.hull = source.hull;
            instance.transform = source.transform.copy();
            instance.materialIndex = materialIndex(materials, source.material);
            hulls[i] = instance;
        }
        for (int i = 0; i < def.meshCount; ++i) {
            b3CompoundMeshDef source = def.meshes[i];
            if (source.materialCount <= 0
                    || source.materialCount > B3_MAX_COMPOUND_MESH_MATERIALS
                    || source.meshData.materialCount != source.materialCount) {
                throw new IllegalArgumentException("compound mesh material count must match its mesh");
            }
            b3CompoundMesh instance = new b3CompoundMesh();
            instance.meshData = source.meshData;
            instance.transform = source.transform.copy();
            instance.scale = source.scale.copy();
            instance.materialCount = source.materialCount;
            instance.materialIndices = new int[B3_MAX_COMPOUND_MESH_MATERIALS];
            for (int j = 0; j < source.materialCount; ++j) {
                instance.materialIndices[j] = materialIndex(materials, source.materials[j]);
            }
            meshes[i] = instance;
        }
        for (int i = 0; i < def.sphereCount; ++i) {
            b3CompoundSphereDef source = def.spheres[i];
            b3CompoundSphere instance = new b3CompoundSphere();
            instance.sphere = copySphere(source.sphere);
            instance.materialIndex = materialIndex(materials, source.material);
            spheres[i] = instance;
        }
        b3CompoundData compound = new b3CompoundData();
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
        // The native layout deduplicates geometry by content and gives the compound its own copies.
        return B3CompoundFormat.read(B3CompoundFormat.write(compound));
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
        if (compound == null || compound.version != B3CompoundFormat.VERSION) {
            throw new IllegalArgumentException("invalid compound");
        }
        byte[] bytes = B3CompoundFormat.write(compound);
        if (invalidate) {
            compound.tree.nodes = new b3TreeNode[0];
        }
        return bytes;
    }

    static b3CompoundData convertFromBytes(byte[] raw, int byteCount) {
        if (raw == null || byteCount != raw.length) {
            return null;
        }
        try {
            return B3CompoundFormat.read(raw);
        } catch (IllegalArgumentException | IndexOutOfBoundsException error) {
            return null;
        }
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

    private static b3Capsule copyCapsule(b3Capsule value) {
        return new b3Capsule(value.center1, value.center2, value.radius);
    }

    private static b3Sphere copySphere(b3Sphere value) {
        return new b3Sphere(value.center, value.radius);
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }
}
