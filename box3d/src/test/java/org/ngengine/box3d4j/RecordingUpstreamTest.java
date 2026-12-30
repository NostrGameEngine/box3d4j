package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_IS_NULL;
import static org.ngengine.box3d4j.B3.b3Body_GetType;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3LoadRecordingFromFile;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3RecPlayer_Create;
import static org.ngengine.box3d4j.B3.b3RecPlayer_Destroy;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetBodyCount;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetBodyId;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetDivergeFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrameQuery;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrameQueryCount;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetInfo;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetKeyframeBudget;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetKeyframeBytes;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetKeyframeInterval;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetKeyframeMinInterval;
import static org.ngengine.box3d4j.B3.b3RecPlayer_HasDiverged;
import static org.ngengine.box3d4j.B3.b3RecPlayer_IsAtEnd;
import static org.ngengine.box3d4j.B3.b3RecPlayer_SeekFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_SetKeyframePolicy;
import static org.ngengine.box3d4j.B3.b3RecPlayer_StepFrame;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3SaveRecordingToFile;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3World_CastMover;
import static org.ngengine.box3d4j.B3.b3World_CastRay;
import static org.ngengine.box3d4j.B3.b3World_CastRayClosest;
import static org.ngengine.box3d4j.B3.b3World_CastShape;
import static org.ngengine.box3d4j.B3.b3World_CollideMover;
import static org.ngengine.box3d4j.B3.b3World_OverlapAABB;
import static org.ngengine.box3d4j.B3.b3World_OverlapShape;
import static org.ngengine.box3d4j.B3.b3World_SetGravity;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_recQueryCastRay;
import static org.ngengine.box3d4j.B3.b3_recQueryOverlapAABB;
import static org.ngengine.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;

/**
 * Direct translations of the non-player recording cases in upstream test_recording.c.
 */
final class RecordingUpstreamTest {
    /**
     * Direct port of upstream RecordingTest / SphereRoundTrip.
     */
    @Test
    void sphereRoundTripValidates() {
        b3Recording recording = b3CreateRecording(0);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3World_StartRecording(world, recording);
            b3World_SetGravity(world, new b3Vec3(0.0f, -10.0f, 0.0f));

            b3BodyDef groundDef = b3DefaultBodyDef();
            groundDef.type = b3_staticBody;
            b3BodyId ground = b3CreateBody(world, groundDef);
            b3CreateHullShape(ground, b3DefaultShapeDef(),
                    b3MakeBoxHull(50.0f, 1.0f, 50.0f).base);

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(0.0f, 5.0f, 0.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3ShapeDef sphereDef = b3DefaultShapeDef();
            sphereDef.density = 1.0f;
            b3CreateSphereShape(body, sphereDef,
                    new b3Sphere(new b3Vec3(), 0.5f));

            for (int i = 0; i < 30; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(world);

            byte[] data = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(data, data.length, 1));
        } finally {
            b3DestroyWorld(world);
            b3DestroyRecording(recording);
        }
    }

    /**
     * Direct port of upstream RecordingTest / HullDedup.
     */
    @Test
    void sharedHullUsesOneRegistryEntry() {
        b3Vec3[] points = {
                new b3Vec3(-1.0f, -1.0f, -1.0f), new b3Vec3(1.0f, -1.0f, -1.0f),
                new b3Vec3(1.0f, 1.0f, -1.0f), new b3Vec3(-1.0f, 1.0f, -1.0f),
                new b3Vec3(-1.0f, -1.0f, 1.0f), new b3Vec3(1.0f, -1.0f, 1.0f),
                new b3Vec3(1.0f, 1.0f, 1.0f), new b3Vec3(-1.0f, 1.0f, 1.0f)
        };
        b3HullData hull = b3CreateHull(points, points.length, points.length);
        assertNotNull(hull);
        b3Recording recording = b3CreateRecording(0);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3World_StartRecording(world, recording);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            for (int i = 0; i < 3; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos(i * 3.0f, 5.0f, 0.0f);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateHullShape(body, shapeDef, hull);
            }
            for (int i = 0; i < 5; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(world);

            byte[] data = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(data, data.length, 1));
            assertTrue(data.length >= B3RecordingPort.B3_REC_HEADER_SIZE);
            ByteBuffer bytes = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
            long registryOffset = bytes.getLong(32);
            assertTrue(registryOffset > 0 && registryOffset + Integer.BYTES <= data.length);
            assertEquals(1, bytes.getInt(Math.toIntExact(registryOffset)));
        } finally {
            b3DestroyWorld(world);
            b3DestroyRecording(recording);
            b3DestroyHull(hull);
        }
    }

    /**
     * Direct port of upstream RecordingTest / MidStreamNoContacts.
     */
    @Test
    void midStreamSnapshotWithoutContactsValidates() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(0);
        try {
            b3World_SetGravity(world, new b3Vec3(0.0f, -10.0f, 0.0f));
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 0.5f);
            for (int i = 0; i < 4; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos(i * 10.0f, 50.0f, 0.0f);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateSphereShape(body, shapeDef, sphere);
            }
            for (int i = 0; i < 10; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }

            b3World_StartRecording(world, recording);
            for (int i = 0; i < 30; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(world);

            byte[] data = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(data, data.length, 1));
        } finally {
            b3DestroyWorld(world);
            b3DestroyRecording(recording);
        }
    }

    /**
     * Direct port of upstream RecordingTest / MidStreamContacts.
     */
    @Test
    void settledMidStreamContactSnapshotValidates() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(0);
        try {
            b3World_SetGravity(world, new b3Vec3(0.0f, -10.0f, 0.0f));

            b3BodyDef groundDef = b3DefaultBodyDef();
            groundDef.type = b3_staticBody;
            b3BodyId ground = b3CreateBody(world, groundDef);
            b3CreateHullShape(ground, b3DefaultShapeDef(),
                    b3MakeBoxHull(50.0f, 1.0f, 50.0f).base);

            b3ShapeDef dynamicShape = b3DefaultShapeDef();
            dynamicShape.density = 1.0f;
            for (int i = 0; i < 3; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos(i * 2.0f - 2.0f, 5.0f, 0.0f);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateHullShape(body, dynamicShape,
                        b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);
            }
            for (int i = 0; i < 60; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }

            b3World_StartRecording(world, recording);
            for (int i = 0; i < 30; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(world);

            byte[] data = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(data, data.length, 1));
        } finally {
            b3DestroyWorld(world);
            b3DestroyRecording(recording);
        }
    }

    /**
     * Direct port of upstream RecordingTest / SeekWithHull.
     */
    @Test
    void customHullRecordingSeeksToMiddleAndZero() {
        b3Vec3[] points = {
                new b3Vec3(-1.0f, -1.0f, -1.0f), new b3Vec3(1.0f, -1.0f, -1.0f),
                new b3Vec3(1.0f, 1.0f, -1.0f), new b3Vec3(-1.0f, 1.0f, -1.0f),
                new b3Vec3(-1.0f, -1.0f, 1.0f), new b3Vec3(1.0f, -1.0f, 1.0f),
                new b3Vec3(1.0f, 1.0f, 1.0f), new b3Vec3(-1.0f, 1.0f, 1.0f)
        };
        b3HullData hull = b3CreateHull(points, points.length, points.length);
        assertNotNull(hull);
        b3Recording recording = b3CreateRecording(0);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3RecPlayer player = null;
        try {
            b3World_SetGravity(world, new b3Vec3(0.0f, -10.0f, 0.0f));
            b3World_StartRecording(world, recording);

            b3BodyDef groundDef = b3DefaultBodyDef();
            groundDef.type = b3_staticBody;
            b3BodyId ground = b3CreateBody(world, groundDef);
            b3CreateHullShape(ground, b3DefaultShapeDef(),
                    b3MakeBoxHull(20.0f, 1.0f, 20.0f).base);

            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            for (int i = 0; i < 3; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos(i * 4.0f - 4.0f, 5.0f, 0.0f);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateHullShape(body, shapeDef, hull);
            }

            int totalFrames = 40;
            for (int i = 0; i < totalFrames; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(world);

            byte[] data = b3Recording_GetData(recording);
            player = b3RecPlayer_Create(data, data.length, 1);
            assertNotNull(player);
            while (!b3RecPlayer_IsAtEnd(player)) {
                b3RecPlayer_StepFrame(player);
            }
            assertFalse(b3RecPlayer_HasDiverged(player));

            b3RecPlayer_SeekFrame(player, totalFrames / 2);
            assertEquals(totalFrames / 2, b3RecPlayer_GetFrame(player));
            assertFalse(b3RecPlayer_HasDiverged(player));
            b3RecPlayer_SeekFrame(player, 0);
            assertEquals(0, b3RecPlayer_GetFrame(player));
        } finally {
            if (player != null) {
                b3RecPlayer_Destroy(player);
            }
            b3DestroyWorld(world);
            b3DestroyRecording(recording);
            b3DestroyHull(hull);
        }
    }

    /**
     * Direct port of upstream RecordingTest / PlayerAccessors.
     */
    @Test
    void populatedSeedPlayerAccessorsAndPolicyMatchUpstream() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(0);
        b3RecPlayer player = null;
        try {
            b3World_SetGravity(world, new b3Vec3(0.0f, -10.0f, 0.0f));

            b3BodyDef groundDef = b3DefaultBodyDef();
            groundDef.type = b3_staticBody;
            b3BodyId ground = b3CreateBody(world, groundDef);
            b3CreateHullShape(ground, b3DefaultShapeDef(),
                    b3MakeBoxHull(20.0f, 1.0f, 20.0f).base);

            int dynamicCount = 4;
            b3ShapeDef boxShape = b3DefaultShapeDef();
            boxShape.density = 1.0f;
            for (int i = 0; i < dynamicCount; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos(0.0f, 2.0f + i * 1.5f, 0.0f);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateHullShape(body, boxShape,
                        b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);
            }

            for (int i = 0; i < 10; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            b3World_StartRecording(world, recording);
            int totalFrames = 80;
            for (int i = 0; i < totalFrames; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(world);

            byte[] data = b3Recording_GetData(recording);
            player = b3RecPlayer_Create(data, data.length, 1);
            assertNotNull(player);

            b3RecPlayerInfo info = b3RecPlayer_GetInfo(player);
            assertEquals(totalFrames, info.frameCount);
            assertEquals(4, info.subStepCount);
            assertTrue(info.timeStep > 0.0f);
            b3Vec3 extent = b3Sub(info.bounds.upperBound, info.bounds.lowerBound);
            assertTrue(extent.x > 0.0f && extent.y > 0.0f && extent.z > 0.0f);

            assertEquals(1 + dynamicCount, b3RecPlayer_GetBodyCount(player));
            b3BodyId replayGround = b3RecPlayer_GetBodyId(player, 0);
            assertTrue(b3Body_IsValid(replayGround));
            assertEquals(b3_staticBody, b3Body_GetType(replayGround));
            for (int i = 1; i <= dynamicCount; ++i) {
                b3BodyId body = b3RecPlayer_GetBodyId(player, i);
                assertTrue(b3Body_IsValid(body));
                assertEquals(b3_dynamicBody, b3Body_GetType(body));
            }
            assertTrue(B3_IS_NULL(b3RecPlayer_GetBodyId(player, 1 + dynamicCount)));

            b3RecPlayer_SeekFrame(player, totalFrames);
            assertFalse(b3RecPlayer_HasDiverged(player));
            assertEquals(-1, b3RecPlayer_GetDivergeFrame(player));

            b3BodyId before = b3RecPlayer_GetBodyId(player, 2);
            b3RecPlayer_SeekFrame(player, totalFrames / 2);
            b3RecPlayer_SeekFrame(player, totalFrames);
            b3BodyId after = b3RecPlayer_GetBodyId(player, 2);
            assertEquals(before.index1, after.index1);
            assertEquals(before.world0, after.world0);
            assertEquals(before.generation, after.generation);

            assertEquals(16, b3RecPlayer_GetKeyframeMinInterval(player));
            b3RecPlayer_SetKeyframePolicy(player, 256L * 1024L * 1024L, 8);
            assertEquals(8, b3RecPlayer_GetKeyframeMinInterval(player));
            assertEquals(8, b3RecPlayer_GetKeyframeInterval(player));
            assertEquals(256L * 1024L * 1024L, b3RecPlayer_GetKeyframeBudget(player));
            assertEquals(0, b3RecPlayer_GetKeyframeBytes(player));
        } finally {
            if (player != null) {
                b3RecPlayer_Destroy(player);
            }
            b3DestroyWorld(world);
            b3DestroyRecording(recording);
        }
    }

    /**
     * Direct port of upstream RecordingTest / QueryReplay.
     */
    @Test
    void allSevenRecordedQueriesReplayAtMidFrame() {
        b3Recording recording = b3CreateRecording(0);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3RecPlayer player = null;
        try {
            b3World_SetGravity(world, new b3Vec3(0.0f, -10.0f, 0.0f));
            b3BodyDef groundDef = b3DefaultBodyDef();
            groundDef.type = b3_staticBody;
            b3BodyId ground = b3CreateBody(world, groundDef);
            b3CreateHullShape(ground, b3DefaultShapeDef(),
                    b3MakeBoxHull(20.0f, 1.0f, 20.0f).base);

            for (int i = 0; i < 4; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos(i - 1.5f, 3.0f, 0.0f);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3ShapeDef sphereDef = b3DefaultShapeDef();
                sphereDef.density = 1.0f;
                b3CreateSphereShape(body, sphereDef,
                        new b3Sphere(new b3Vec3(), 0.5f));
            }

            b3World_StartRecording(world, recording);
            b3QueryFilter filter = b3DefaultQueryFilter();
            int totalFrames = 30;
            for (int i = 0; i < totalFrames; ++i) {
                b3Pos origin = new b3Pos(0.0f, 6.0f, 0.0f);
                b3Vec3 translation = new b3Vec3(0.0f, -8.0f, 0.0f);
                b3AABB aabb = new b3AABB(
                        new b3Vec3(-5.0f, -1.0f, -5.0f),
                        new b3Vec3(5.0f, 6.0f, 5.0f));
                b3ShapeProxy proxy = new b3ShapeProxy(
                        new b3Vec3[] { new b3Vec3() }, 1, 0.5f);
                b3Capsule mover = new b3Capsule(
                        new b3Vec3(), new b3Vec3(0.0f, 1.0f, 0.0f), 0.3f);

                b3World_OverlapAABB(world, aabb, filter,
                        (b3ShapeId shapeId, Object context) -> true, null);
                b3World_OverlapShape(world, origin, proxy, filter,
                        (b3ShapeId shapeId, Object context) -> true, null);
                b3World_CastRay(world, origin, translation, filter,
                        (b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, long material,
                                int triangleIndex, int childIndex, Object context) -> fraction,
                        null);
                b3World_CastRayClosest(world, origin, translation, filter);
                b3World_CastShape(world, origin, proxy, translation, filter,
                        (b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, long material,
                                int triangleIndex, int childIndex, Object context) -> fraction,
                        null);
                b3World_CastMover(world, origin, mover, translation, filter,
                        (b3ShapeId shapeId, Object context) -> true, null);
                b3World_CollideMover(world, origin, mover, filter,
                        (b3ShapeId shapeId, b3PlaneResult[] planes, int planeCount, Object context) -> true,
                        null);
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(world);

            byte[] data = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(data, data.length, 1));
            player = b3RecPlayer_Create(data, data.length, 1);
            assertNotNull(player);
            b3RecPlayer_SeekFrame(player, 15);
            assertFalse(b3RecPlayer_HasDiverged(player));
            assertEquals(7, b3RecPlayer_GetFrameQueryCount(player));
            assertEquals(b3_recQueryOverlapAABB,
                    b3RecPlayer_GetFrameQuery(player, 0).type);

            boolean sawCastRay = false;
            for (int i = 0; i < b3RecPlayer_GetFrameQueryCount(player); ++i) {
                b3RecQueryInfo info = b3RecPlayer_GetFrameQuery(player, i);
                if (info.type == b3_recQueryCastRay) {
                    sawCastRay = true;
                    assertTrue(info.hitCount > 0);
                }
            }
            assertTrue(sawCastRay);
        } finally {
            if (player != null) {
                b3RecPlayer_Destroy(player);
            }
            b3DestroyWorld(world);
            b3DestroyRecording(recording);
        }
    }

    /**
     * Direct port of upstream RecordingTest / TaggedQuery.
     */
    @Test
    void taggedQueriesSurviveFileRoundTrip() throws Exception {
        Path file = Files.createTempFile("box3d4j-tagged-query", ".b3rec");
        b3Recording recording = b3CreateRecording(0);
        b3Recording loaded = null;
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3RecPlayer player = null;
        try {
            b3BodyDef groundDef = b3DefaultBodyDef();
            groundDef.type = b3_staticBody;
            b3BodyId ground = b3CreateBody(world, groundDef);
            b3CreateHullShape(ground, b3DefaultShapeDef(),
                    b3MakeBoxHull(20.0f, 1.0f, 20.0f).base);
            b3World_StartRecording(world, recording);

            b3QueryFilter bullet53 = b3DefaultQueryFilter();
            bullet53.id = 53;
            bullet53.name = "bullet";
            b3QueryFilter bullet54 = b3DefaultQueryFilter();
            bullet54.id = 54;
            bullet54.name = "bullet";
            b3QueryFilter untagged = b3DefaultQueryFilter();
            long key53 = B3RecordingPort.hashQueryTag(53, "bullet");
            long key54 = B3RecordingPort.hashQueryTag(54, "bullet");
            assertNotEquals(0, key53);
            assertNotEquals(0, key54);
            assertNotEquals(key53, key54);

            for (int i = 0; i < 10; ++i) {
                b3Pos origin = new b3Pos(0.0f, 6.0f, 0.0f);
                b3Vec3 translation = new b3Vec3(0.0f, -8.0f, 0.0f);
                b3AABB aabb = new b3AABB(
                        new b3Vec3(-5.0f, -1.0f, -5.0f),
                        new b3Vec3(5.0f, 6.0f, 5.0f));
                b3World_CastRay(world, origin, translation, bullet53,
                        (b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, long material,
                                int triangleIndex, int childIndex, Object context) -> fraction,
                        null);
                b3World_CastRay(world, origin, translation, bullet54,
                        (b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, long material,
                                int triangleIndex, int childIndex, Object context) -> fraction,
                        null);
                b3World_OverlapAABB(world, aabb, untagged,
                        (b3ShapeId shapeId, Object context) -> true, null);
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(world);

            byte[] data = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(data, data.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, file.toString()));
            loaded = b3LoadRecordingFromFile(file.toString());
            assertNotNull(loaded);
            byte[] loadedData = b3Recording_GetData(loaded);
            player = b3RecPlayer_Create(loadedData, loadedData.length, 1);
            assertNotNull(player);

            b3RecPlayer_SeekFrame(player, 5);
            assertFalse(b3RecPlayer_HasDiverged(player));
            assertEquals(3, b3RecPlayer_GetFrameQueryCount(player));
            boolean saw53 = false;
            boolean saw54 = false;
            boolean sawUntagged = false;
            for (int i = 0; i < b3RecPlayer_GetFrameQueryCount(player); ++i) {
                b3RecQueryInfo info = b3RecPlayer_GetFrameQuery(player, i);
                if (info.key == key53) {
                    saw53 = true;
                    assertEquals(53, info.id);
                    assertEquals("bullet", info.name);
                } else if (info.key == key54) {
                    saw54 = true;
                    assertEquals(54, info.id);
                    assertEquals("bullet", info.name);
                } else {
                    sawUntagged = true;
                    assertEquals(0, info.key);
                    assertEquals(0, info.id);
                    assertNull(info.name);
                }
            }
            assertTrue(saw53 && saw54 && sawUntagged);
        } finally {
            if (player != null) {
                b3RecPlayer_Destroy(player);
            }
            if (loaded != null) {
                b3DestroyRecording(loaded);
            }
            b3DestroyWorld(world);
            b3DestroyRecording(recording);
            Files.deleteIfExists(file);
        }
    }
}
