package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_OverlapShape;
import static org.ngengine.box3d4j.B3.b3CollideMoverAndCompound;
import static org.ngengine.box3d4j.B3.b3ConvertCompoundToBytes;
import static org.ngengine.box3d4j.B3.b3CreateBakedCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateCompound;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyCompound;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3GetCompoundMaterials;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3OverlapCompound;
import static org.ngengine.box3d4j.B3.b3Pos_zero;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3ShapeCastCompound;
import static org.ngengine.box3d4j.B3.b3TransformPoint;
import static org.ngengine.box3d4j.B3.b3ValidateCompound;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_OverlapShape;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.junit.jupiter.api.Test;

/**
 * Direct current native compound/query regressions, including nested child and body transforms.
 */
final class CurrentCompoundQueryTest {
    @Test
    void CompoundShapeCastMiss() {
        b3CompoundData compound = spheres(5);
        try {
            b3ShapeCastInput input = cast(new b3Vec3(0, 5, 0));
            assertFalse(b3ShapeCastCompound(compound, input).hit);
            input.proxy.count = 0;
            assertFalse(b3ShapeCastCompound(compound, input).hit);
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void CompoundShapeCastHullNormalRotation() {
        b3CompoundData compound = hull(1, new b3Vec3(5, 0, 0), b3Vec3_axisZ, 0.5f * B3_PI);
        try {
            b3CastOutput out = b3ShapeCastCompound(compound, cast(b3Vec3_zero));
            assertTrue(out.hit);
            assertEquals(3.75f / 20, out.fraction, 1e-3f);
            vector(new b3Vec3(-1, 0, 0), out.normal);
            vector(new b3Vec3(4, 0, 0), out.point);
            assertEquals(0, out.childIndex);
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void CompoundOverlapTransformed() {
        b3CompoundData compound = spheres(-3, 3);
        b3Transform pose = new b3Transform(new b3Vec3(10, 20, 30),
                b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI));
        try {
            assertFalse(b3OverlapCompound(compound, pose, point(pose.p, 0.25f)));
            assertTrue(b3OverlapCompound(compound, pose,
                    point(b3TransformPoint(pose, new b3Vec3(3, 0, 0)), 0.1f)));
            assertFalse(b3OverlapCompound(compound, pose, point(new b3Vec3(3, 0, 0), 0.1f)));
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void CompoundOverlapSegmentProxy() {
        b3CompoundData compound = spheres(-3, 3);
        b3Transform pose = new b3Transform(new b3Vec3(-40, 15, 7),
                b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.5f * B3_PI));
        try {
            b3Vec3 first = b3TransformPoint(pose, new b3Vec3(-1, 0, 0));
            b3ShapeProxy gap = new b3ShapeProxy(new b3Vec3[] {
                    first, b3TransformPoint(pose, new b3Vec3(1, 0, 0)) }, 2, 0.25f);
            assertFalse(b3OverlapCompound(compound, pose, gap));
            gap.points[1] = b3TransformPoint(pose, new b3Vec3(2.9f, 0, 0));
            assertTrue(b3OverlapCompound(compound, pose, gap));
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void CompoundOverlapChildTypes() {
        b3MeshData mesh = b3CreateBoxMesh(b3Vec3_zero, new b3Vec3(0.5f, 0.5f, 0.5f), false);
        b3CompoundDef def = new b3CompoundDef();
        b3CompoundCapsuleDef capsule = new b3CompoundCapsuleDef();
        capsule.capsule = new b3Capsule(new b3Vec3(-10, 0, 0), new b3Vec3(-9, 0, 0), 0.25f);
        def.capsules = new b3CompoundCapsuleDef[] { capsule };
        def.capsuleCount = 1;
        b3CompoundHullDef hull = new b3CompoundHullDef();
        hull.hull = b3MakeCubeHull(0.5f).base;
        hull.transform = new b3Transform(b3Vec3_zero,
                b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f * B3_PI));
        def.hulls = new b3CompoundHullDef[] { hull };
        def.hullCount = 1;
        b3CompoundMeshDef childMesh = new b3CompoundMeshDef();
        childMesh.meshData = mesh;
        childMesh.transform = new b3Transform(new b3Vec3(10, 0, 0),
                b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.5f * B3_PI));
        childMesh.scale = b3Vec3_one;
        childMesh.materials = new b3SurfaceMaterial[] { b3DefaultSurfaceMaterial() };
        childMesh.materialCount = 1;
        def.meshes = new b3CompoundMeshDef[] { childMesh };
        def.meshCount = 1;
        def.spheres = new b3CompoundSphereDef[] { sphere(20) };
        def.sphereCount = 1;
        b3CompoundData compound = b3CreateCompound(def);
        b3Transform pose = new b3Transform(new b3Vec3(100, 200, 300),
                b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI));
        try {
            for (b3Vec3 local : new b3Vec3[] { new b3Vec3(-9.5f, 0, 0), b3Vec3_zero,
                    new b3Vec3(10, 0.45f, 0), new b3Vec3(20, 0, 0) }) {
                assertTrue(b3OverlapCompound(compound, pose, point(b3TransformPoint(pose, local), 0.1f)));
            }
            assertFalse(b3OverlapCompound(compound, pose,
                    point(b3TransformPoint(pose, new b3Vec3(5, 0, 0)), 0.1f)));
        } finally {
            b3DestroyCompound(compound);
            b3DestroyMesh(mesh);
        }
    }

    @Test
    void CompoundMoverRotatedChild() {
        b3CompoundData compound = hull(0.5f, b3Vec3_zero, b3Vec3_axisZ, 0.5f * B3_PI);
        try {
            b3PlaneResult[] planes = new b3PlaneResult[8];
            int count = b3CollideMoverAndCompound(planes, 8, compound,
                    new b3Capsule(new b3Vec3(-0.1f, 0.6f, 0), new b3Vec3(0.1f, 0.6f, 0), 0.2f));
            assertTrue(count >= 1);
            vector(b3Vec3_axisY, planes[0].plane.normal);
            assertEquals(0.5f, planes[0].point.y, 1e-3f);
            assertEquals(0, planes[0].childIndex);
            assertEquals(77, b3GetCompoundMaterials(compound)[planes[0].materialIndex].userMaterialId);
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void CompoundSerializeBadNodeCount() {
        b3CompoundData compound = spheres(-3, 3);
        try {
            byte[] bytes = b3ConvertCompoundToBytes(compound);
            ByteBuffer header = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN);
            int count = header.getInt(44);
            header.putInt(44, bytes.length);
            assertNull(b3ValidateCompound(bytes, bytes.length));
            header.putInt(44, Integer.MAX_VALUE);
            assertNull(b3ValidateCompound(bytes, bytes.length));
            header.putInt(44, count);
            assertNotNull(b3ValidateCompound(bytes, bytes.length));
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void OverlapCompoundRotatedBody() {
        b3CompoundData compound = spheres(-3, 3);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Transform pose = new b3Transform(new b3Vec3(10, 20, 30),
                b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI));
        try {
            b3BodyDef def = b3DefaultBodyDef();
            def.position = new b3Pos(pose.p);
            def.rotation = pose.q;
            b3BodyId body = b3CreateBody(world, def);
            b3CreateBakedCompoundShape(body, b3DefaultShapeDef(), compound);
            b3WorldTransform transform = new b3WorldTransform(def.position, def.rotation);
            b3ShapeProxy hit = point(b3TransformPoint(pose, new b3Vec3(3, 0, 0)), 0.1f);
            assertEquals(1, overlap(world, b3Pos_zero, hit));
            assertTrue(b3Body_OverlapShape(body, b3Pos_zero, hit, b3DefaultQueryFilter(), transform));
            b3ShapeProxy gap = point(pose.p, 0.25f);
            assertEquals(0, overlap(world, b3Pos_zero, gap));
            assertFalse(b3Body_OverlapShape(body, b3Pos_zero, gap, b3DefaultQueryFilter(), transform));
        } finally {
            b3DestroyWorld(world);
            b3DestroyCompound(compound);
        }
    }

    @Test
    void OverlapHullProxyEquivalence() {
        b3WorldId world = boxWorld(10, 1);
        try {
            for (float x : new float[] { 10, 100 }) {
                b3BoxHull baked = b3MakeTransformedBoxHull(5, 5, 5,
                        new b3Transform(new b3Vec3(x, 0, 0), b3Quat_identity));
                b3BoxHull local = b3MakeCubeHull(5);
                int hits = overlap(world, b3Pos_zero, new b3ShapeProxy(baked.boxPoints, 8, 0));
                assertEquals(x == 10 ? 1 : 0, hits);
                assertEquals(hits, overlap(world, new b3Pos(x, 0, 0),
                        new b3ShapeProxy(local.boxPoints, 8, 0)));
            }
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void OverlapHullProxyRotation() {
        b3WorldId world = boxWorld(3, 0.5f);
        try {
            for (int turn = 0; turn < 2; ++turn) {
                b3BoxHull hull = b3MakeTransformedBoxHull(4, 0.3f, 0.3f,
                        new b3Transform(b3Vec3_zero,
                                b3MakeQuatFromAxisAngle(b3Vec3_axisY, turn * 0.5f * B3_PI)));
                assertEquals(turn == 0 ? 1 : 0,
                        overlap(world, b3Pos_zero, new b3ShapeProxy(hull.boxPoints, 8, 0)));
            }
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static b3WorldId boxWorld(float x, float extent) {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3BodyDef def = b3DefaultBodyDef();
        def.position = new b3Pos(x, 0, 0);
        b3CreateHullShape(b3CreateBody(world, def), b3DefaultShapeDef(), b3MakeCubeHull(extent).base);
        b3World_Step(world, 1.0f / 60, 1);
        return world;
    }

    private static int overlap(b3WorldId world, b3Pos origin, b3ShapeProxy proxy) {
        int[] count = { 0 };
        b3World_OverlapShape(world, origin, proxy, b3DefaultQueryFilter(),
                (b3ShapeId id, Object context) -> {
                    ++count[0];
                    return true;
                }, null);
        return count[0];
    }

    private static b3CompoundData hull(float extent, b3Vec3 p, b3Vec3 axis, float angle) {
        b3CompoundHullDef hull = new b3CompoundHullDef();
        hull.hull = b3MakeCubeHull(extent).base;
        hull.transform = new b3Transform(p, b3MakeQuatFromAxisAngle(axis, angle));
        hull.material.userMaterialId = 77;
        b3CompoundDef def = new b3CompoundDef();
        def.hulls = new b3CompoundHullDef[] { hull };
        def.hullCount = 1;
        return b3CreateCompound(def);
    }

    private static b3CompoundData spheres(float... positions) {
        b3CompoundDef def = new b3CompoundDef();
        def.sphereCount = positions.length;
        def.spheres = new b3CompoundSphereDef[positions.length];
        for (int i = 0; i < positions.length; ++i) {
            def.spheres[i] = sphere(positions[i]);
        }
        if (positions.length == 1) {
            def.spheres[0].sphere.radius = 1;
        }
        return b3CreateCompound(def);
    }

    private static b3CompoundSphereDef sphere(float x) {
        b3CompoundSphereDef sphere = new b3CompoundSphereDef();
        sphere.sphere = new b3Sphere(new b3Vec3(x, 0, 0), 0.5f);
        return sphere;
    }

    private static b3ShapeProxy point(b3Vec3 p, float radius) {
        return new b3ShapeProxy(new b3Vec3[] { p }, 1, radius);
    }

    private static b3ShapeCastInput cast(b3Vec3 p) {
        b3ShapeCastInput input = new b3ShapeCastInput();
        input.proxy = point(p, 0.25f);
        input.translation = new b3Vec3(20, 0, 0);
        input.maxFraction = 1;
        return input;
    }

    private static void vector(b3Vec3 expected, b3Vec3 actual) {
        assertEquals(expected.x, actual.x, 1e-3f);
        assertEquals(expected.y, actual.y, 1e-3f);
        assertEquals(expected.z, actual.z, 1e-3f);
    }
}
