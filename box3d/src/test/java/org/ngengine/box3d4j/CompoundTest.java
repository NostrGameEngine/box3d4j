package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CollideMoverAndCompound;
import static org.ngengine.box3d4j.B3.b3ConvertBytesToCompound;
import static org.ngengine.box3d4j.B3.b3ConvertCompoundToBytes;
import static org.ngengine.box3d4j.B3.b3CreateCompound;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3GetCompoundCapsule;
import static org.ngengine.box3d4j.B3.b3GetCompoundMaterials;
import static org.ngengine.box3d4j.B3.b3GetCompoundSphere;
import static org.ngengine.box3d4j.B3.b3OverlapCompound;
import static org.ngengine.box3d4j.B3.b3QueryCompound;
import static org.ngengine.box3d4j.B3.b3RayCastCompound;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

final class CompoundTest {
    @Test
    void creationOwnsChildrenAndSharesEqualMaterials() {
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        material.userMaterialId = 42;
        b3CompoundCapsuleDef capsule = new b3CompoundCapsuleDef();
        capsule.capsule = new b3Capsule(new b3Vec3(-2, 0, 0), new b3Vec3(-1, 0, 0), 0.5f);
        capsule.material = material;
        b3CompoundSphereDef sphere = new b3CompoundSphereDef();
        sphere.sphere = new b3Sphere(new b3Vec3(2, 0, 0), 0.75f);
        sphere.material = material;
        b3CompoundDef def = new b3CompoundDef();
        def.capsules = new b3CompoundCapsuleDef[] { capsule };
        def.capsuleCount = 1;
        def.spheres = new b3CompoundSphereDef[] { sphere };
        def.sphereCount = 1;
        b3CompoundData compound = b3CreateCompound(def);
        assertEquals(1, compound.materialCount);
        assertEquals(2, compound.tree.proxyCount);
        capsule.capsule.center1.x = 100;
        sphere.sphere.radius = 100;
        material.userMaterialId = 99;
        assertEquals(-2.0f, b3GetCompoundCapsule(compound, 0).capsule.center1.x);
        assertEquals(0.75f, b3GetCompoundSphere(compound, 0).sphere.radius);
        assertEquals(42L, b3GetCompoundMaterials(compound)[0].userMaterialId);
    }

    @Test
    void compoundQueriesCastsOverlapAndMoverUseChildTree() {
        b3CompoundSphereDef sphere = new b3CompoundSphereDef();
        sphere.sphere = new b3Sphere(new b3Vec3(2, 0, 0), 1.0f);
        b3CompoundDef def = new b3CompoundDef();
        def.spheres = new b3CompoundSphereDef[] { sphere };
        def.sphereCount = 1;
        b3CompoundData compound = b3CreateCompound(def);
        b3ShapeProxy overlap = new b3ShapeProxy(new b3Vec3[] { new b3Vec3(2, 0, 0) }, 1, 0.1f);
        assertTrue(b3OverlapCompound(compound, b3Transform_identity, overlap));
        overlap.points[0].y = 5;
        assertFalse(b3OverlapCompound(compound, b3Transform_identity, overlap));
        b3CastOutput ray = b3RayCastCompound(compound,
                new b3RayCastInput(new b3Vec3(-2, 0, 0), new b3Vec3(8, 0, 0), 1));
        assertTrue(ray.hit);
        assertEquals(0, ray.childIndex);
        int[] queries = { 0 };
        b3QueryCompound(compound, new b3AABB(new b3Vec3(-10, -10, -10), new b3Vec3(10, 10, 10)),
                (b3CompoundData shape, int index, Object context) -> {
                    queries[0] += 1;
                    return true;
                }, null);
        assertEquals(1, queries[0]);
        assertEquals(1, b3CollideMoverAndCompound(new b3PlaneResult[2], 2, compound,
                new b3Capsule(new b3Vec3(1.8f, 0.8f, 0), new b3Vec3(2.2f, 0.8f, 0), 0.25f)));
    }

    @Test
    void compoundBlobRoundTripValidatesVersionAndLength() {
        b3CompoundSphereDef sphere = new b3CompoundSphereDef();
        sphere.sphere = new b3Sphere(new b3Vec3(1, 2, 3), 0.5f);
        b3CompoundDef def = new b3CompoundDef();
        def.spheres = new b3CompoundSphereDef[] { sphere };
        def.sphereCount = 1;
        byte[] bytes = b3ConvertCompoundToBytes(b3CreateCompound(def));
        b3CompoundData loaded = b3ConvertBytesToCompound(bytes, bytes.length);
        assertEquals(1, loaded.sphereCount);
        assertEquals(1.0f, loaded.spheres[0].sphere.center.x);
        assertEquals(null, b3ConvertBytesToCompound(bytes, bytes.length - 1));
        byte[] badVersion = bytes.clone();
        badVersion[0] ^= 1;
        assertEquals(null, b3ConvertBytesToCompound(badVersion, badVersion.length));
    }
}
