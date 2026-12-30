package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_COMPOUND_VERSION;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3CollideMoverAndCompound;
import static org.ngengine.box3d4j.B3.b3ComputeCompoundAABB;
import static org.ngengine.box3d4j.B3.b3ConvertBytesToCompound;
import static org.ngengine.box3d4j.B3.b3ConvertCompoundToBytes;
import static org.ngengine.box3d4j.B3.b3CreateBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateCompound;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DestroyCompound;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3GetCompoundCapsule;
import static org.ngengine.box3d4j.B3.b3GetCompoundChild;
import static org.ngengine.box3d4j.B3.b3GetCompoundHull;
import static org.ngengine.box3d4j.B3.b3GetCompoundMaterials;
import static org.ngengine.box3d4j.B3.b3GetCompoundSphere;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3OverlapCompound;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3QueryCompound;
import static org.ngengine.box3d4j.B3.b3RayCastCompound;
import static org.ngengine.box3d4j.B3.b3ShapeCastCompound;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_capsuleShape;
import static org.ngengine.box3d4j.B3.b3_hullShape;
import static org.ngengine.box3d4j.B3.b3_meshShape;
import static org.ngengine.box3d4j.B3.b3_sphereShape;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Direct translations of the creation, material, and blob-sharing block in test_compound.c.
 */
final class CompoundUpstreamTest {
    @Test
    void compoundCreateMixed() {
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3CompoundCapsuleDef capsule = capsuleDef(0, material);
        capsule.capsule = new b3Capsule(new b3Vec3(-1, 0, 0),
                new b3Vec3(1, 0, 0), 0.25f);

        b3CompoundHullDef hull = hullDef(b3MakeBoxHull(0.5f, 0.5f, 0.5f).base,
                0, material);
        b3MeshData meshData = b3CreateBoxMesh(b3Vec3_zero,
                new b3Vec3(0.5f, 0.5f, 0.5f), false);
        b3CompoundMeshDef mesh = meshDef(meshData, 0, material);
        b3CompoundSphereDef sphereA = sphereDef(5, material);
        b3CompoundSphereDef sphereB = sphereDef(-5, material);

        b3CompoundDef def = new b3CompoundDef();
        def.capsules = new b3CompoundCapsuleDef[] { capsule };
        def.capsuleCount = 1;
        def.hulls = new b3CompoundHullDef[] { hull };
        def.hullCount = 1;
        def.meshes = new b3CompoundMeshDef[] { mesh };
        def.meshCount = 1;
        def.spheres = new b3CompoundSphereDef[] { sphereA, sphereB };
        def.sphereCount = 2;

        b3CompoundData compound = b3CreateCompound(def);
        try {
            assertNotNull(compound);
            assertEquals(B3_COMPOUND_VERSION, compound.version);
            assertTrue(compound.byteCount > 0);
            assertEquals(1, compound.capsuleCount);
            assertEquals(1, compound.hullCount);
            assertEquals(1, compound.meshCount);
            assertEquals(2, compound.sphereCount);
            assertEquals(1, compound.materialCount);
            assertEquals(1, compound.sharedHullCount);
            assertEquals(1, compound.sharedMeshCount);
            assertTrue(compound.nodeCount > 0);
            assertEquals(compound.nodeCount, compound.tree.nodeEnd);
            assertNotNull(compound.tree.nodes);
        } finally {
            b3DestroyCompound(compound);
            b3DestroyMesh(meshData);
        }
    }

    @Test
    void compoundCreateSingleType() {
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();

        b3CompoundDef capsuleOnly = new b3CompoundDef();
        capsuleOnly.capsules = new b3CompoundCapsuleDef[] { capsuleDef(0, material) };
        capsuleOnly.capsuleCount = 1;
        b3CompoundData capsule = b3CreateCompound(capsuleOnly);
        assertEquals(1, capsule.capsuleCount);
        assertEquals(0, capsule.hullCount);
        assertEquals(0, capsule.meshCount);
        assertEquals(0, capsule.sphereCount);
        b3DestroyCompound(capsule);

        b3CompoundDef hullOnly = new b3CompoundDef();
        hullOnly.hulls = new b3CompoundHullDef[] { hullDef(
                b3MakeBoxHull(1, 1, 1).base, 0, material) };
        hullOnly.hullCount = 1;
        b3CompoundData hull = b3CreateCompound(hullOnly);
        assertEquals(1, hull.hullCount);
        assertEquals(1, hull.sharedHullCount);
        assertEquals(0, hull.capsuleCount);
        b3DestroyCompound(hull);

        b3MeshData meshData = b3CreateBoxMesh(b3Vec3_zero, b3Vec3_one, false);
        b3CompoundDef meshOnly = new b3CompoundDef();
        meshOnly.meshes = new b3CompoundMeshDef[] { meshDef(meshData, 0, material) };
        meshOnly.meshCount = 1;
        b3CompoundData mesh = b3CreateCompound(meshOnly);
        assertEquals(1, mesh.meshCount);
        assertEquals(1, mesh.sharedMeshCount);
        b3DestroyCompound(mesh);
        b3DestroyMesh(meshData);

        b3CompoundDef sphereOnly = new b3CompoundDef();
        b3CompoundSphereDef sphereDef = sphereDef(0, material);
        sphereDef.sphere.radius = 1.0f;
        sphereOnly.spheres = new b3CompoundSphereDef[] { sphereDef };
        sphereOnly.sphereCount = 1;
        b3CompoundData sphere = b3CreateCompound(sphereOnly);
        assertEquals(1, sphere.sphereCount);
        b3DestroyCompound(sphere);
    }

    @Test
    void compoundMaterialDedup() {
        b3SurfaceMaterial material = material(0.4f, 7);
        b3CompoundCapsuleDef[] capsules = new b3CompoundCapsuleDef[3];
        for (int i = 0; i < capsules.length; ++i) {
            capsules[i] = capsuleDef(i, material);
        }

        b3CompoundData compound = createCapsuleCompound(capsules);
        try {
            assertEquals(1, compound.materialCount);
            for (int i = 0; i < capsules.length; ++i) {
                assertEquals(0, b3GetCompoundCapsule(compound, i).materialIndex);
            }
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void compoundMaterialDistinct() {
        b3CompoundCapsuleDef[] capsules = new b3CompoundCapsuleDef[3];
        for (int i = 0; i < capsules.length; ++i) {
            capsules[i] = capsuleDef(i, material(0.1f * (i + 1), i + 1));
        }

        b3CompoundData compound = createCapsuleCompound(capsules);
        try {
            assertEquals(3, compound.materialCount);
            b3SurfaceMaterial[] materials = b3GetCompoundMaterials(compound);
            assertNotNull(materials);
            for (int i = 0; i < capsules.length; ++i) {
                int materialIndex = b3GetCompoundCapsule(compound, i).materialIndex;
                assertTrue(materialIndex >= 0 && materialIndex < 3);
                assertEquals(i + 1L, materials[materialIndex].userMaterialId);
            }
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void compoundMaterialCrossShape() {
        b3SurfaceMaterial material = material(0.5f, 99);
        b3CompoundDef def = new b3CompoundDef();
        def.capsules = new b3CompoundCapsuleDef[] { capsuleDef(0, material) };
        def.capsuleCount = 1;
        def.hulls = new b3CompoundHullDef[] { hullDef(
                b3MakeBoxHull(0.5f, 0.5f, 0.5f).base, 0, material) };
        def.hullCount = 1;
        def.spheres = new b3CompoundSphereDef[] { sphereDef(5, material) };
        def.sphereCount = 1;

        b3CompoundData compound = b3CreateCompound(def);
        try {
            assertEquals(1, compound.materialCount);
            assertEquals(0, b3GetCompoundCapsule(compound, 0).materialIndex);
            assertEquals(0, b3GetCompoundHull(compound, 0).materialIndex);
            assertEquals(0, b3GetCompoundSphere(compound, 0).materialIndex);
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void compoundMaterialMeshShared() {
        b3SurfaceMaterial material = material(0.3f, 11);
        b3MeshData meshData = b3CreateBoxMesh(b3Vec3_zero, b3Vec3_one, false);
        assertEquals(1, meshData.materialCount);
        b3CompoundDef def = new b3CompoundDef();
        def.meshes = new b3CompoundMeshDef[] { meshDef(meshData, 0, material) };
        def.meshCount = 1;
        def.spheres = new b3CompoundSphereDef[] { sphereDef(5, material) };
        def.sphereCount = 1;

        b3CompoundData compound = b3CreateCompound(def);
        try {
            assertEquals(1, compound.materialCount);
        } finally {
            b3DestroyCompound(compound);
            b3DestroyMesh(meshData);
        }
    }

    @Test
    void compoundHullSharingPointer() {
        b3HullData hullData = b3MakeBoxHull(1, 1, 1).base;
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3CompoundHullDef[] hulls = new b3CompoundHullDef[3];
        for (int i = 0; i < hulls.length; ++i) {
            hulls[i] = hullDef(hullData, 4 * i, material);
        }

        b3CompoundData compound = createHullCompound(hulls);
        try {
            assertEquals(3, compound.hullCount);
            assertEquals(1, compound.sharedHullCount);
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void compoundHullSharingContent() {
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3HullData hullA = b3MakeBoxHull(1, 1, 1).base;
        b3HullData hullB = b3MakeBoxHull(1, 1, 1).base;
        assertNotSame(hullA, hullB);

        b3CompoundData compound = createHullCompound(new b3CompoundHullDef[] {
                hullDef(hullA, 0, material), hullDef(hullB, 5, material)
        });
        try {
            assertEquals(1, compound.sharedHullCount);
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void compoundHullDistinct() {
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3CompoundData compound = createHullCompound(new b3CompoundHullDef[] {
                hullDef(b3MakeBoxHull(1, 1, 1).base, 0, material),
                hullDef(b3MakeBoxHull(2, 1, 1).base, 5, material)
        });
        try {
            assertEquals(2, compound.sharedHullCount);
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void compoundMeshSharingPointer() {
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3MeshData meshData = b3CreateBoxMesh(b3Vec3_zero, b3Vec3_one, false);
        b3CompoundMeshDef[] meshes = new b3CompoundMeshDef[3];
        for (int i = 0; i < meshes.length; ++i) {
            meshes[i] = meshDef(meshData, 4 * i, material);
        }

        b3CompoundData compound = createMeshCompound(meshes);
        try {
            assertEquals(3, compound.meshCount);
            assertEquals(1, compound.sharedMeshCount);
        } finally {
            b3DestroyCompound(compound);
            b3DestroyMesh(meshData);
        }
    }

    @Test
    void compoundMeshSharingContent() {
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3MeshData meshA = b3CreateBoxMesh(b3Vec3_zero, b3Vec3_one, false);
        b3MeshData meshB = b3CreateBoxMesh(b3Vec3_zero, b3Vec3_one, false);
        assertNotSame(meshA, meshB);

        b3CompoundData compound = createMeshCompound(new b3CompoundMeshDef[] {
                meshDef(meshA, 0, material), meshDef(meshB, 5, material)
        });
        try {
            assertEquals(1, compound.sharedMeshCount);
        } finally {
            b3DestroyCompound(compound);
            b3DestroyMesh(meshA);
            b3DestroyMesh(meshB);
        }
    }

    @Test
    void compoundMeshDistinct() {
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3MeshData meshA = b3CreateBoxMesh(b3Vec3_zero, b3Vec3_one, false);
        b3MeshData meshB = b3CreateBoxMesh(b3Vec3_zero, new b3Vec3(2, 1, 1), false);
        b3CompoundData compound = createMeshCompound(new b3CompoundMeshDef[] {
                meshDef(meshA, 0, material), meshDef(meshB, 5, material)
        });
        try {
            assertEquals(2, compound.sharedMeshCount);
        } finally {
            b3DestroyCompound(compound);
            b3DestroyMesh(meshA);
            b3DestroyMesh(meshB);
        }
    }

    @Test
    void compoundChildDispatch() {
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3MeshData meshData = b3CreateBoxMesh(b3Vec3_zero,
                new b3Vec3(0.5f, 0.5f, 0.5f), false);
        b3CompoundCapsuleDef capsuleA = capsuleDef(0, material);
        capsuleA.capsule.radius = 0.2f;
        b3CompoundCapsuleDef capsuleB = capsuleDef(0, material);
        capsuleB.capsule = new b3Capsule(new b3Vec3(0, 2, 0),
                new b3Vec3(1, 2, 0), 0.2f);
        b3CompoundHullDef hull = hullDef(b3MakeBoxHull(0.5f, 0.5f, 0.5f).base,
                5, material);
        b3CompoundMeshDef mesh = meshDef(meshData, 0, material);
        mesh.transform.p.z = 5;
        b3CompoundSphereDef sphere = sphereDef(-5, material);

        b3CompoundDef def = new b3CompoundDef();
        def.capsules = new b3CompoundCapsuleDef[] { capsuleA, capsuleB };
        def.capsuleCount = 2;
        def.hulls = new b3CompoundHullDef[] { hull };
        def.hullCount = 1;
        def.meshes = new b3CompoundMeshDef[] { mesh };
        def.meshCount = 1;
        def.spheres = new b3CompoundSphereDef[] { sphere };
        def.sphereCount = 1;

        b3CompoundData compound = b3CreateCompound(def);
        try {
            assertEquals(b3_capsuleShape, b3GetCompoundChild(compound, 0).type);
            assertEquals(b3_capsuleShape, b3GetCompoundChild(compound, 1).type);
            assertEquals(b3_hullShape, b3GetCompoundChild(compound, 2).type);
            assertEquals(b3_meshShape, b3GetCompoundChild(compound, 3).type);
            assertEquals(b3_sphereShape, b3GetCompoundChild(compound, 4).type);

            b3ChildShape capsule = b3GetCompoundChild(compound, 0);
            assertVec(b3Vec3_zero, capsule.transform.p, Math.ulp(1.0f));
            assertEquals(1.0f, capsule.capsule.center2.x, Math.ulp(1.0f));
            b3ChildShape sphereChild = b3GetCompoundChild(compound, 4);
            assertEquals(0.0f, sphereChild.transform.p.x, Math.ulp(1.0f));
            assertEquals(-5.0f, sphereChild.sphere.center.x, Math.ulp(1.0f));
            assertEquals(5.0f, b3GetCompoundChild(compound, 2).transform.p.x,
                    Math.ulp(1.0f));
            b3ChildShape meshChild = b3GetCompoundChild(compound, 3);
            assertEquals(5.0f, meshChild.transform.p.z, Math.ulp(1.0f));
            assertNotNull(meshChild.mesh.data);
        } finally {
            b3DestroyCompound(compound);
            b3DestroyMesh(meshData);
        }
    }

    @Test
    void compoundAabbContainsChildren() {
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3CompoundSphereDef sphereA = sphereDef(-3, material);
        sphereA.sphere.radius = 1.0f;
        b3CompoundSphereDef sphereB = sphereDef(4, material);
        sphereB.sphere.radius = 0.5f;
        b3CompoundData compound = createSphereCompound(sphereA, sphereB);
        try {
            b3AABB local = b3ComputeCompoundAABB(compound, b3Transform_identity);
            assertTrue(local.lowerBound.x <= -4.0f + 1e-5f);
            assertTrue(local.upperBound.x >= 4.5f - 1e-5f);
            assertTrue(local.lowerBound.y <= -1.0f + 1e-5f);
            assertTrue(local.upperBound.y >= 1.0f - 1e-5f);

            b3Transform transform = new b3Transform(new b3Vec3(10, 20, 30),
                    b3Quat_identity);
            b3AABB world = b3ComputeCompoundAABB(compound, transform);
            assertEquals(local.lowerBound.x + 10, world.lowerBound.x, 1e-4f);
            assertEquals(local.upperBound.y + 20, world.upperBound.y, 1e-4f);
            assertEquals(local.lowerBound.z + 30, world.lowerBound.z, 1e-4f);
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void compoundRayCastMiss() {
        b3CompoundData compound = createSphereCompound(
                sphereDef(0, b3DefaultSurfaceMaterial()));
        try {
            b3CastOutput output = b3RayCastCompound(compound,
                    new b3RayCastInput(new b3Vec3(-5, 5, 0), new b3Vec3(10, 0, 0), 1));
            assertFalse(output.hit);
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void compoundRayCastClosest() {
        b3CompoundSphereDef near = sphereDef(5, material(0.4f, 100));
        near.sphere.radius = 1.0f;
        b3CompoundSphereDef far = sphereDef(10, material(0.4f, 200));
        far.sphere.radius = 1.0f;
        b3CompoundData compound = createSphereCompound(near, far);
        try {
            b3CastOutput output = b3RayCastCompound(compound,
                    new b3RayCastInput(new b3Vec3(), new b3Vec3(20, 0, 0), 1));
            assertTrue(output.hit);
            assertEquals(0.2f, output.fraction, 1e-4f);
            assertEquals(-1.0f, output.normal.x, 1e-4f);
            assertEquals(0, output.childIndex);
            assertEquals(100L,
                    b3GetCompoundMaterials(compound)[output.materialIndex].userMaterialId);
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void compoundRayCastHullNormalRotation() {
        b3CompoundHullDef hull = hullDef(b3MakeBoxHull(1, 1, 1).base, 5,
                b3DefaultSurfaceMaterial());
        hull.transform.q = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI);
        b3CompoundData compound = createHullCompound(new b3CompoundHullDef[] { hull });
        try {
            b3CastOutput output = b3RayCastCompound(compound,
                    new b3RayCastInput(new b3Vec3(), new b3Vec3(20, 0, 0), 1));
            assertTrue(output.hit);
            assertEquals(0.2f, output.fraction, 1e-4f);
            assertVec(new b3Vec3(-1, 0, 0), output.normal, 1e-3f);
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void compoundShapeCastClosest() {
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3CompoundSphereDef sphereA = sphereDef(5, material);
        sphereA.sphere.radius = 1.0f;
        b3CompoundSphereDef sphereB = sphereDef(10, material);
        sphereB.sphere.radius = 1.0f;
        b3CompoundData compound = createSphereCompound(sphereA, sphereB);
        try {
            b3ShapeCastInput input = new b3ShapeCastInput();
            input.proxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3() }, 1, 0.25f);
            input.translation = new b3Vec3(20, 0, 0);
            input.maxFraction = 1.0f;
            input.canEncroach = false;
            b3CastOutput output = b3ShapeCastCompound(compound, input);
            assertTrue(output.hit);
            assertEquals(3.75f / 20.0f, output.fraction, 1e-3f);
            assertEquals(0, output.childIndex);
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void compoundOverlap() {
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3CompoundData compound = createSphereCompound(
                sphereDef(-3, material), sphereDef(3, material));
        try {
            b3ShapeProxy gap = new b3ShapeProxy(new b3Vec3[] { new b3Vec3() }, 1, 0.25f);
            assertFalse(b3OverlapCompound(compound, b3Transform_identity, gap));
            b3ShapeProxy hit = new b3ShapeProxy(new b3Vec3[] { new b3Vec3(3, 0, 0) },
                    1, 0.1f);
            assertTrue(b3OverlapCompound(compound, b3Transform_identity, hit));
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void compoundQuery() {
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3CompoundData compound = createSphereCompound(
                sphereDef(-10, material), sphereDef(0, material), sphereDef(10, material));
        try {
            int[] middleCount = { 0 };
            int[] middleIndex = { -1 };
            b3QueryCompound(compound,
                    new b3AABB(new b3Vec3(-1, -1, -1), new b3Vec3(1, 1, 1)),
                    (b3CompoundData shape, int childIndex, Object context) -> {
                        middleIndex[0] = childIndex;
                        middleCount[0] += 1;
                        return true;
                    }, null);
            assertEquals(1, middleCount[0]);
            assertEquals(1, middleIndex[0]);

            b3AABB wide = new b3AABB(new b3Vec3(-20, -1, -1),
                    new b3Vec3(20, 1, 1));
            int[] stopped = { 0 };
            b3QueryCompound(compound, wide, (b3CompoundData shape, int childIndex, Object context) -> {
                stopped[0] += 1;
                return false;
            }, null);
            assertEquals(1, stopped[0]);

            int[] all = { 0 };
            b3QueryCompound(compound, wide, (b3CompoundData shape, int childIndex, Object context) -> {
                all[0] += 1;
                return true;
            }, null);
            assertEquals(3, all[0]);
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void compoundMover() {
        b3HullData box = b3MakeBoxHull(0.5f, 0.5f, 0.5f).base;
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3CompoundData compound = createHullCompound(new b3CompoundHullDef[] {
                hullDef(box, -1, material), hullDef(box, 1, material)
        });
        try {
            b3Capsule mover = new b3Capsule(new b3Vec3(-1, 0.6f, 0),
                    new b3Vec3(1, 0.6f, 0), 0.2f);
            b3PlaneResult[] planes = new b3PlaneResult[8];
            int planeCount = b3CollideMoverAndCompound(planes, planes.length,
                    compound, mover);
            assertTrue(planeCount >= 2);
            int upPlanes = 0;
            for (int i = 0; i < planeCount; ++i) {
                if (planes[i].plane.normal.y > 0.9f) {
                    upPlanes += 1;
                }
            }
            assertTrue(upPlanes >= 2);
            assertTrue(b3CollideMoverAndCompound(new b3PlaneResult[1], 1,
                    compound, mover) <= 1);
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void compoundSerializeRoundtrip() {
        b3MeshData meshData = b3CreateBoxMesh(b3Vec3_zero,
                new b3Vec3(0.5f, 0.5f, 0.5f), false);
        b3CompoundData original = buildSerializableCompound(meshData);
        b3AABB aabbA = b3ComputeCompoundAABB(original, b3Transform_identity);
        b3RayCastInput rayInput = new b3RayCastInput(new b3Vec3(),
                new b3Vec3(20, 0, 0), 1);
        b3CastOutput rayA = b3RayCastCompound(original, rayInput);
        assertTrue(rayA.hit);
        int byteCount = original.byteCount;
        byte[] bytes = b3ConvertCompoundToBytes(original).clone();
        b3DestroyCompound(original);

        b3CompoundData restored = b3ConvertBytesToCompound(bytes, byteCount);
        try {
            assertNotNull(restored);
            assertEquals(byteCount, restored.byteCount);
            assertEquals(1, restored.capsuleCount);
            assertEquals(1, restored.hullCount);
            assertEquals(1, restored.meshCount);
            assertEquals(1, restored.sphereCount);
            assertNotNull(restored.tree.nodes);
            b3AABB aabbB = b3ComputeCompoundAABB(restored, b3Transform_identity);
            assertEquals(aabbA.lowerBound.x, aabbB.lowerBound.x, 1e-5f);
            assertEquals(aabbA.upperBound.z, aabbB.upperBound.z, 1e-5f);
            b3CastOutput rayB = b3RayCastCompound(restored, rayInput);
            assertEquals(rayA.hit, rayB.hit);
            assertEquals(rayA.fraction, rayB.fraction, 1e-5f);
            assertEquals(rayA.childIndex, rayB.childIndex);
        } finally {
            b3DestroyCompound(restored);
            b3DestroyMesh(meshData);
        }
    }

    @Test
    void compoundSerializeBadVersion() {
        b3MeshData meshData = b3CreateBoxMesh(b3Vec3_zero,
                new b3Vec3(0.5f, 0.5f, 0.5f), false);
        b3CompoundData compound = buildSerializableCompound(meshData);
        byte[] bytes = b3ConvertCompoundToBytes(compound).clone();
        b3DestroyCompound(compound);
        bytes[0] ^= 1;
        assertNull(b3ConvertBytesToCompound(bytes, bytes.length));
        b3DestroyMesh(meshData);
    }

    @Test
    void compoundSerializeWrongByteCount() {
        b3MeshData meshData = b3CreateBoxMesh(b3Vec3_zero,
                new b3Vec3(0.5f, 0.5f, 0.5f), false);
        b3CompoundData compound = buildSerializableCompound(meshData);
        byte[] bytes = b3ConvertCompoundToBytes(compound).clone();
        b3DestroyCompound(compound);
        assertNull(b3ConvertBytesToCompound(bytes, bytes.length + 1));
        b3DestroyMesh(meshData);
    }

    private static b3SurfaceMaterial material(float friction, long userId) {
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        material.friction = friction;
        material.userMaterialId = userId;
        return material;
    }

    private static b3CompoundCapsuleDef capsuleDef(float x, b3SurfaceMaterial material) {
        b3CompoundCapsuleDef capsule = new b3CompoundCapsuleDef();
        capsule.capsule = new b3Capsule(new b3Vec3(x, 0, 0),
                new b3Vec3(x + 1, 0, 0), 0.25f);
        capsule.material = material;
        return capsule;
    }

    private static b3CompoundSphereDef sphereDef(float x, b3SurfaceMaterial material) {
        b3CompoundSphereDef sphere = new b3CompoundSphereDef();
        sphere.sphere = new b3Sphere(new b3Vec3(x, 0, 0), 0.5f);
        sphere.material = material;
        return sphere;
    }

    private static b3CompoundHullDef hullDef(b3HullData hullData, float x,
            b3SurfaceMaterial material) {
        b3CompoundHullDef hull = new b3CompoundHullDef();
        hull.hull = hullData;
        hull.transform.p.x = x;
        hull.material = material;
        return hull;
    }

    private static b3CompoundMeshDef meshDef(b3MeshData meshData, float x,
            b3SurfaceMaterial material) {
        b3CompoundMeshDef mesh = new b3CompoundMeshDef();
        mesh.meshData = meshData;
        mesh.transform.p.x = x;
        mesh.materials = new b3SurfaceMaterial[] { material };
        mesh.materialCount = 1;
        return mesh;
    }

    private static b3CompoundData createCapsuleCompound(b3CompoundCapsuleDef[] capsules) {
        b3CompoundDef def = new b3CompoundDef();
        def.capsules = capsules;
        def.capsuleCount = capsules.length;
        return b3CreateCompound(def);
    }

    private static b3CompoundData createHullCompound(b3CompoundHullDef[] hulls) {
        b3CompoundDef def = new b3CompoundDef();
        def.hulls = hulls;
        def.hullCount = hulls.length;
        return b3CreateCompound(def);
    }

    private static b3CompoundData createMeshCompound(b3CompoundMeshDef[] meshes) {
        b3CompoundDef def = new b3CompoundDef();
        def.meshes = meshes;
        def.meshCount = meshes.length;
        return b3CreateCompound(def);
    }

    private static b3CompoundData createSphereCompound(b3CompoundSphereDef... spheres) {
        b3CompoundDef def = new b3CompoundDef();
        def.spheres = spheres;
        def.sphereCount = spheres.length;
        return b3CreateCompound(def);
    }

    private static b3CompoundData buildSerializableCompound(b3MeshData meshData) {
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3CompoundCapsuleDef capsule = capsuleDef(-2, material);
        capsule.capsule.radius = 0.2f;
        b3CompoundHullDef hull = hullDef(b3MakeBoxHull(0.5f, 0.5f, 0.5f).base,
                5, material);
        b3CompoundMeshDef mesh = meshDef(meshData, 0, material);
        mesh.transform.p.z = 5;
        b3CompoundDef def = new b3CompoundDef();
        def.capsules = new b3CompoundCapsuleDef[] { capsule };
        def.capsuleCount = 1;
        def.hulls = new b3CompoundHullDef[] { hull };
        def.hullCount = 1;
        def.meshes = new b3CompoundMeshDef[] { mesh };
        def.meshCount = 1;
        def.spheres = new b3CompoundSphereDef[] { sphereDef(-5, material) };
        def.sphereCount = 1;
        return b3CreateCompound(def);
    }

    private static void assertVec(b3Vec3 expected, b3Vec3 actual, float tolerance) {
        assertEquals(expected.x, actual.x, tolerance, "x");
        assertEquals(expected.y, actual.y, tolerance, "y");
        assertEquals(expected.z, actual.z, tolerance, "z");
    }
}
