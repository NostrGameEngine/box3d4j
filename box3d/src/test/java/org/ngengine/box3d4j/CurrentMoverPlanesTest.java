package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_CollideMover;
import static org.ngengine.box3d4j.B3.b3CollideMoverAndCapsule;
import static org.ngengine.box3d4j.B3.b3CollideMoverAndCompound;
import static org.ngengine.box3d4j.B3.b3CollideMoverAndHeightField;
import static org.ngengine.box3d4j.B3.b3CollideMoverAndHull;
import static org.ngengine.box3d4j.B3.b3CollideMoverAndMesh;
import static org.ngengine.box3d4j.B3.b3CollideMoverAndSphere;
import static org.ngengine.box3d4j.B3.b3CreateBakedCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyCompound;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3World_CollideMover;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;

final class CurrentMoverPlanesTest {
    @Test
    void nativePlanesWindingMetadataAndWorldMaterialRemappingMatch() throws Exception {
        ByteBuffer fixture;
        try (InputStream resource = getClass().getResourceAsStream("mover-planes.bin.gz");
                GZIPInputStream gzip = new GZIPInputStream(resource)) {
            fixture = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        assertEquals(5, fixture.getInt());
        byte[][] blobs = new byte[5][];
        for (int i = 0; i < blobs.length; i++) {
            blobs[i] = new byte[fixture.getInt()];
            fixture.get(blobs[i]);
        }
        b3HullData hull = B3HullFormat.read(blobs[0]);
        b3MeshData mesh = B3MeshFormat.read(blobs[1]);
        b3HeightFieldData[] heights = { B3HeightFieldFormat.read(blobs[2]),
                B3HeightFieldFormat.read(blobs[3]) };
        b3CompoundData compound = B3CompoundFormat.read(blobs[4]);
        b3Sphere sphere = new b3Sphere(new b3Vec3(.25f, .1f, -.5f), .75f);
        b3Capsule capsule = new b3Capsule(new b3Vec3(-.75f, 0, 0), new b3Vec3(.75f, 0, 0), .5f);
        Stats stats = new Stats();
        try {
            assertEquals(9, fixture.getInt());
            for (int kind = 0; kind < 9; kind++) {
                assertEquals(kind, fixture.getInt());
                b3Vec3 scale = vector(fixture);
                b3BodyDef bd = b3DefaultBodyDef();
                bd.position = new b3Pos(vector(fixture));
                bd.rotation = new b3Quat(vector(fixture), fixture.getFloat());
                b3Pos origin = new b3Pos(vector(fixture));
                b3WorldTransform transform = new b3WorldTransform(bd.position, bd.rotation);
                b3WorldDef wd = b3DefaultWorldDef();
                wd.gravity = new b3Vec3();
                b3WorldId world = B3.b3CreateWorld(wd);
                try {
                    b3BodyId body = b3CreateBody(world, bd);
                    b3ShapeDef sd = b3DefaultShapeDef();
                    sd.materials = new b3SurfaceMaterial[3];
                    sd.materialCount = kind % 3 + 1;
                    for (int i = 0; i < 3; i++) {
                        sd.materials[i] = b3DefaultSurfaceMaterial();
                        sd.materials[i].userMaterialId = 101L + i * 101L;
                    }
                    if (kind == 0) {
                        b3CreateSphereShape(body, sd, sphere);
                    } else if (kind == 1) {
                        b3CreateCapsuleShape(body, sd, capsule);
                    } else if (kind == 2) {
                        b3CreateHullShape(body, sd, hull);
                    } else if (kind <= 5) {
                        b3CreateMeshShape(body, sd, mesh, scale);
                    } else if (kind <= 7) {
                        b3CreateHeightFieldShape(body, sd, heights[kind - 6]);
                    } else {
                        sd.materials = null;
                        sd.materialCount = 0;
                        b3CreateBakedCompoundShape(body, sd, compound);
                    }
                    assertEquals(256, fixture.getInt());
                    for (int sample = 0; sample < 256; sample++) {
                        String context = "kind=" + kind + " sample=" + sample;
                        assertEquals(sample, fixture.getInt());
                        int capacity = fixture.getInt();
                        b3Capsule mover = capsule(fixture);
                        b3PlaneResult[] planes = new b3PlaneResult[64];
                        planes[0] = new b3PlaneResult();
                        planes[0].triangleIndex = planes[0].childIndex = planes[0].materialIndex = -123;
                        int count;
                        if (kind == 0) {
                            count = b3CollideMoverAndSphere(planes[0], sphere, mover);
                        } else if (kind == 1) {
                            count = b3CollideMoverAndCapsule(planes[0], capsule, mover);
                        } else if (kind == 2) {
                            count = b3CollideMoverAndHull(planes[0], hull, mover);
                        } else if (kind <= 5) {
                            count = b3CollideMoverAndMesh(planes, capacity, new b3Mesh(mesh, scale), mover);
                        } else if (kind <= 7) {
                            count = b3CollideMoverAndHeightField(planes, capacity, heights[kind - 6], mover);
                        } else {
                            count = b3CollideMoverAndCompound(planes, capacity, compound, mover);
                        }
                        assertPlanes(fixture, planes, count, context + " direct", stats);
                        stats.direct += count;
                        b3Capsule query = capsule(fixture);
                        int expectedCallbacks = fixture.getInt();
                        int[] calls = { 0 };
                        b3World_CollideMover(world, origin, query, b3DefaultQueryFilter(),
                                (b3ShapeId id, b3PlaneResult[] results, int n, Object ignored) -> {
                                    assertTrue(calls[0]++ < expectedCallbacks,
                                            context + " unexpected world callback");
                                    assertEquals(fixture.getInt(), id.index1, context + " world shape");
                                    assertPlanes(fixture, results, n, context + " world", stats);
                                    stats.world += n;
                                    return true;
                                }, null);
                        assertEquals(expectedCallbacks, calls[0], context + " world callbacks");
                        b3BodyPlaneResult[] bodyPlanes = new b3BodyPlaneResult[64];
                        int bodyCount = b3Body_CollideMover(body, bodyPlanes, 64, origin, query,
                                b3DefaultQueryFilter(), transform);
                        assertEquals(fixture.getInt(), bodyCount, context + " body count");
                        for (int i = 0; i < bodyCount; i++) {
                            assertEquals(fixture.getInt(), bodyPlanes[i].shapeId.index1,
                                    context + " body shape");
                            assertPlanes(fixture, new b3PlaneResult[] { bodyPlanes[i].result }, 1,
                                    context + " body", stats);
                        }
                        stats.body += bodyCount;
                    }
                } finally {
                    b3DestroyWorld(world);
                }
            }
        } finally {
            b3DestroyCompound(compound);
            b3DestroyHeightField(heights[0]);
            b3DestroyHeightField(heights[1]);
            b3DestroyMesh(mesh);
            b3DestroyHull(hull);
        }
        assertFalse(fixture.hasRemaining());
        assertTrue(stats.direct > 500 && stats.world > 500 && stats.body > 100,
                "native corpus must exercise each query path");
        assertTrue(stats.maxChild >= 260 && stats.maxMaterial >= 260,
                "compound indices must retain more than eight bits");
    }

    private static void assertPlanes(ByteBuffer bytes, b3PlaneResult[] planes, int count, String context,
            Stats stats) {
        assertEquals(bytes.getInt(), count, context + " count");
        for (int i = 0; i < count; i++) {
            b3PlaneResult p = planes[i];
            String c = context + " plane=" + i;
            assertVector(bytes, p.plane.normal, c + " normal");
            assertFloat(bytes, p.plane.offset, c + " offset");
            assertVector(bytes, p.point, c + " point");
            assertEquals(bytes.getInt(), p.triangleIndex, c + " triangle");
            assertEquals(bytes.getInt(), p.childIndex, c + " child");
            assertEquals(bytes.getInt(), p.materialIndex, c + " material");
            stats.maxChild = Math.max(stats.maxChild, p.childIndex);
            stats.maxMaterial = Math.max(stats.maxMaterial, p.materialIndex);
        }
    }

    private static b3Capsule capsule(ByteBuffer bytes) {
        return new b3Capsule(vector(bytes), vector(bytes), bytes.getFloat());
    }

    private static b3Vec3 vector(ByteBuffer bytes) {
        return new b3Vec3(bytes.getFloat(), bytes.getFloat(), bytes.getFloat());
    }

    private static void assertVector(ByteBuffer bytes, b3Vec3 v, String context) {
        assertFloat(bytes, v.x, context + " x");
        assertFloat(bytes, v.y, context + " y");
        assertFloat(bytes, v.z, context + " z");
    }

    private static void assertFloat(ByteBuffer bytes, float v, String context) {
        assertEquals(bytes.getInt(), Float.floatToRawIntBits(v), context);
    }

    private static final class Stats {
        int direct;
        int world;
        int body;
        int maxChild;
        int maxMaterial;
    }
}
