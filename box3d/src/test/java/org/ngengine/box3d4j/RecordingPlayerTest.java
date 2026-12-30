package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateTransformedHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultDebugDraw;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3LoadRecordingFromFile;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3RecPlayer_Create;
import static org.ngengine.box3d4j.B3.b3RecPlayer_Destroy;
import static org.ngengine.box3d4j.B3.b3RecPlayer_DrawFrameQueries;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetBodyCount;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetBodyId;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetDivergeFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrameCount;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrameQuery;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrameQueryCount;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrameQueryHit;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetInfo;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetKeyframeBudget;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetKeyframeBytes;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetKeyframeInterval;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetKeyframeMinInterval;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetWorldId;
import static org.ngengine.box3d4j.B3.b3RecPlayer_HasDiverged;
import static org.ngengine.box3d4j.B3.b3RecPlayer_IsAtEnd;
import static org.ngengine.box3d4j.B3.b3RecPlayer_Restart;
import static org.ngengine.box3d4j.B3.b3RecPlayer_SeekFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_SetDebugShapeCallbacks;
import static org.ngengine.box3d4j.B3.b3RecPlayer_SetKeyframePolicy;
import static org.ngengine.box3d4j.B3.b3RecPlayer_StepFrame;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3SaveRecordingToFile;
import static org.ngengine.box3d4j.B3.b3Shape_IsValid;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3World_Draw;
import static org.ngengine.box3d4j.B3.b3World_IsValid;
import static org.ngengine.box3d4j.B3.b3World_OverlapAABB;
import static org.ngengine.box3d4j.B3.b3World_SetGravity;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_recQueryOverlapAABB;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import org.junit.jupiter.api.Test;

final class RecordingPlayerTest {
    /**
     * Direct port of upstream RecordingTest / EmptyWorldRoundTrip.
     */
    @Test
    void emptyWorldRoundTripRestartsInPlace() {
        b3Recording recording = b3CreateRecording(0);
        b3WorldId source = b3CreateWorld(b3DefaultWorldDef());
        b3RecPlayer player = null;
        try {
            b3World_StartRecording(source, recording);
            b3World_SetGravity(source, new b3Vec3(0.0f, -10.0f, 0.0f));
            for (int i = 0; i < 10; ++i) {
                b3World_Step(source, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(source);

            byte[] data = b3Recording_GetData(recording);
            assertTrue(data.length >= B3RecordingPort.B3_REC_HEADER_SIZE);
            long snapshotSize = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN)
                    .getLong(24);
            assertTrue(snapshotSize > 0);
            assertTrue(b3ValidateReplay(data, data.length, 1));

            player = b3RecPlayer_Create(data, data.length, 1);
            assertNotNull(player);
            b3WorldId replayWorld = b3RecPlayer_GetWorldId(player);
            while (!b3RecPlayer_IsAtEnd(player)) {
                b3RecPlayer_StepFrame(player);
            }
            assertEquals(10, b3RecPlayer_GetFrame(player));

            b3RecPlayer_Restart(player);
            b3WorldId restartedWorld = b3RecPlayer_GetWorldId(player);
            assertEquals(replayWorld.index1, restartedWorld.index1);
            assertEquals(replayWorld.generation, restartedWorld.generation);
            assertEquals(0, b3RecPlayer_GetFrame(player));
            assertFalse(b3RecPlayer_HasDiverged(player));
        } finally {
            if (player != null) {
                b3RecPlayer_Destroy(player);
            }
            b3DestroyWorld(source);
            b3DestroyRecording(recording);
        }
    }

    /**
     * Direct port of upstream RecordingTest / DebugShapeCallbacks.
     */
    @Test
    void journalCreatedDebugShapesRebuildAndBalanceAcrossRewind() throws Exception {
        Path file = Files.createTempFile("box3d4j-debug-shapes", ".b3rec");
        b3Recording recording = b3CreateRecording(0);
        b3Recording loaded = null;
        b3WorldId source = b3CreateWorld(b3DefaultWorldDef());
        b3RecPlayer player = null;
        int[] created = { 0 };
        int[] destroyed = { 0 };
        try {
            b3World_StartRecording(source, recording);
            b3World_SetGravity(source, new b3Vec3(0.0f, -10.0f, 0.0f));

            b3BodyId ground = b3CreateBody(source, b3DefaultBodyDef());
            b3CreateHullShape(ground, b3DefaultShapeDef(),
                    b3MakeBoxHull(20.0f, 1.0f, 20.0f).base);

            b3HullData box = b3MakeBoxHull(0.5f, 0.5f, 0.5f).base;
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            for (int i = 0; i < 4; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos(0.0f, 1.0f + 1.1f * i, 0.0f);
                b3BodyId body = b3CreateBody(source, bodyDef);
                b3CreateHullShape(body, shapeDef, box);
            }

            int totalFrames = 30;
            for (int i = 0; i < totalFrames; ++i) {
                b3World_Step(source, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(source);
            assertTrue(b3SaveRecordingToFile(recording, file.toString()));
            loaded = b3LoadRecordingFromFile(file.toString());
            assertNotNull(loaded);

            byte[] data = b3Recording_GetData(loaded);
            player = b3RecPlayer_Create(data, data.length, 1);
            assertNotNull(player);
            b3RecPlayer_SetDebugShapeCallbacks(player,
                    (b3DebugShape debugShape, Object context) -> {
                        created[0] += 1;
                        return new Object();
                    },
                    (Object userShape, Object context) -> destroyed[0] += 1, null);
            assertEquals(0, b3RecPlayer_GetFrame(player));

            b3DebugDraw draw = b3DefaultDebugDraw();
            draw.drawShapes = true;
            b3RecPlayer_SeekFrame(player, totalFrames);
            b3World_Draw(b3RecPlayer_GetWorldId(player), draw, ~0L);
            assertTrue(created[0] >= 5);
            assertFalse(b3RecPlayer_HasDiverged(player));

            int createdBeforeRewind = created[0];
            b3RecPlayer_SeekFrame(player, 0);
            b3RecPlayer_SeekFrame(player, totalFrames);
            b3World_Draw(b3RecPlayer_GetWorldId(player), draw, ~0L);
            assertTrue(created[0] > createdBeforeRewind);

            b3RecPlayer_Destroy(player);
            player = null;
            assertEquals(created[0], destroyed[0]);
        } finally {
            if (player != null) {
                b3RecPlayer_Destroy(player);
            }
            if (loaded != null) {
                b3DestroyRecording(loaded);
            }
            b3DestroyWorld(source);
            b3DestroyRecording(recording);
            Files.deleteIfExists(file);
        }
    }

    /**
     * Direct port of upstream RecordingTest / ScrubBackward.
     */
    @Test
    void backwardScrubRestoresEverySelectedFrameHash() {
        b3Recording recording = b3CreateRecording(0);
        b3WorldId source = b3CreateWorld(b3DefaultWorldDef());
        b3RecPlayer player = null;
        try {
            b3World_SetGravity(source, new b3Vec3(0.0f, -10.0f, 0.0f));
            b3World_StartRecording(source, recording);

            b3BodyId ground = b3CreateBody(source, b3DefaultBodyDef());
            b3CreateHullShape(ground, b3DefaultShapeDef(),
                    b3MakeBoxHull(20.0f, 1.0f, 20.0f).base);

            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            for (int i = 0; i < 4; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos(0.0f, 2.0f + i * 1.5f, 0.0f);
                b3BodyId body = b3CreateBody(source, bodyDef);
                b3CreateHullShape(body, shapeDef,
                        b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);
            }

            int totalFrames = 80;
            for (int i = 0; i < totalFrames; ++i) {
                b3World_Step(source, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(source);

            byte[] data = b3Recording_GetData(recording);
            player = b3RecPlayer_Create(data, data.length, 1);
            assertNotNull(player);
            assertEquals(totalFrames, b3RecPlayer_GetFrameCount(player));

            long[] hashes = new long[totalFrames + 1];
            while (!b3RecPlayer_IsAtEnd(player)) {
                b3RecPlayer_StepFrame(player);
                int frame = b3RecPlayer_GetFrame(player);
                if (frame <= totalFrames) {
                    hashes[frame] = B3WorldPort.getWorldStateHashForTest(
                            b3RecPlayer_GetWorldId(player));
                }
            }
            assertEquals(totalFrames, b3RecPlayer_GetFrame(player));
            assertFalse(b3RecPlayer_HasDiverged(player));

            for (int target : new int[] { totalFrames, totalFrames / 2, 5,
                    totalFrames - 1, 0, 1 }) {
                b3RecPlayer_SeekFrame(player, target);
                assertEquals(target, b3RecPlayer_GetFrame(player));
                assertFalse(b3RecPlayer_HasDiverged(player), "frame=" + target);
                if (target > 0) {
                    assertEquals(hashes[target], B3WorldPort.getWorldStateHashForTest(
                            b3RecPlayer_GetWorldId(player)), "frame=" + target);
                }
            }
        } finally {
            if (player != null) {
                b3RecPlayer_Destroy(player);
            }
            b3DestroyWorld(source);
            b3DestroyRecording(recording);
        }
    }

    /**
     * Direct port of upstream RecordingTest / GeometryHashCollision.
     */
    @Test
    void geometryRegistryUsesFullWidthHashAndExactCollisionChains() {
        byte[] p = new byte[16];
        byte[] q = new byte[16];
        Arrays.fill(p, (byte) 0x11);
        Arrays.fill(q, (byte) 0x11);
        q[7] = 0x12;
        long hp = B3RecordingPort.hash64Blob(p);
        long hq = B3RecordingPort.hash64Blob(q);
        assertEquals(0xa91f10234b3a5965L, hp);
        assertEquals(0xaf041f25a8c0251cL, hq);
        assertNotEquals(hp, hq);
        assertNotEquals(hp >>> 32, hq >>> 32);

        long sharedHash = 0xABCD1234L;
        b3Recording registry = b3CreateRecording(0);
        try {
            byte[] blobA = new byte[16];
            byte[] blobB = new byte[16];
            Arrays.fill(blobA, (byte) 0xAA);
            Arrays.fill(blobB, (byte) 0xBB);

            int idA = B3RecordingPort.internGeometry(registry, 0, sharedHash, blobA);
            int idB = B3RecordingPort.internGeometry(registry, 0, sharedHash, blobB);
            assertNotEquals(idA, idB);
            assertEquals(2, registry.registryBytes.size());

            assertEquals(idA,
                    B3RecordingPort.internGeometry(registry, 0, sharedHash, blobA.clone()));
            assertEquals(2, registry.registryBytes.size());
            assertEquals(idB,
                    B3RecordingPort.internGeometry(registry, 0, sharedHash, blobB.clone()));
            assertEquals(2, registry.registryBytes.size());
        } finally {
            b3DestroyRecording(registry);
        }

        b3Recording seeded = b3CreateRecording(0);
        try {
            byte[] slot0 = new byte[16];
            byte[] slot1 = new byte[16];
            Arrays.fill(slot0, (byte) 0xAA);
            Arrays.fill(slot1, (byte) 0xBB);
            assertEquals(0, B3RecordingPort.appendGeometry(seeded, 0, sharedHash, slot0));
            assertEquals(1, B3RecordingPort.appendGeometry(seeded, 0, sharedHash, slot1));
            assertEquals(2, B3RecordingPort.appendGeometry(seeded, 0, sharedHash, slot0));

            int resolved = B3RecordingPort.internGeometry(
                    seeded, 0, sharedHash, slot0.clone());
            assertEquals(3, seeded.registryBytes.size());
            assertTrue(resolved == 0 || resolved == 2);
            assertArrayEquals(slot0, seeded.registryBytes.get(resolved));
        } finally {
            b3DestroyRecording(seeded);
        }
    }

    /**
     * Direct port of upstream RecordingTest / ReservedHeaderBytes.
     */
    @Test
    void replayIgnoresReservedHeaderBytes() {
        b3Recording recording = b3CreateRecording(0);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3World_StartRecording(world, recording);
            b3World_SetGravity(world, new b3Vec3(0.0f, -10.0f, 0.0f));
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(0.0f, 5.0f, 0.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            b3CreateSphereShape(body, shapeDef,
                    new b3Sphere(new b3Vec3(), 0.5f));
            for (int i = 0; i < 10; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(world);

            byte[] patched = b3Recording_GetData(recording);
            assertTrue(patched.length >= B3RecordingPort.B3_REC_HEADER_SIZE);
            patched[11] = (byte) 0xAB;
            patched[16] = (byte) 0xCD;
            patched[17] = (byte) 0xEF;
            patched[18] = 0x12;
            patched[19] = 0x34;
            patched[20] = 0x56;
            patched[21] = 0x78;
            patched[22] = (byte) 0x9A;
            patched[23] = (byte) 0xBC;
            assertTrue(b3ValidateReplay(patched, patched.length, 1));
        } finally {
            b3DestroyWorld(world);
            b3DestroyRecording(recording);
        }
    }

    /**
     * Direct port of upstream RecordingTest / TransformedHullRoundTrip.
     */
    @Test
    void transformedHullRoundTripsPastReplayKeyframeInterval() {
        b3Vec3[] points = {
                new b3Vec3(-1, -1, -1), new b3Vec3(1, -1, -1),
                new b3Vec3(1, 1, -1), new b3Vec3(-1, 1, -1),
                new b3Vec3(-1, -1, 1), new b3Vec3(1, -1, 1),
                new b3Vec3(1, 1, 1), new b3Vec3(-1, 1, 1)
        };
        b3HullData hull = b3CreateHull(points, points.length, points.length);
        assertNotNull(hull);
        b3Recording recording = b3CreateRecording(0);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3World_StartRecording(world, recording);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            b3Transform transform = new b3Transform(
                    new b3Vec3(0.25f, 0.0f, -0.5f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.3f));
            b3Vec3 scale = new b3Vec3(1.5f, 0.5f, 2.0f);
            for (int i = 0; i < 3; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos(i * 3.0f, 5.0f, 0.0f);
                b3BodyId body = b3CreateBody(world, bodyDef);
                assertTrue(b3Shape_IsValid(
                        b3CreateTransformedHullShape(body, shapeDef, hull, transform, scale)));
            }

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(0.0f, 10.0f, 0.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            assertTrue(b3Shape_IsValid(b3CreateHullShape(body, shapeDef, hull)));
            for (int i = 0; i < 20; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(world);

            byte[] data = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(data, data.length, 1));
            assertTrue(b3ValidateReplay(data, data.length, 4));

            b3RecPlayer player = b3RecPlayer_Create(data, data.length, 4);
            assertNotNull(player);
            try {
                b3RecPlayer_SetKeyframePolicy(player, 64L * 1024L * 1024L, 4);
                int seededRegistryCount = player.keyframeRegistry.registryBytes.size();
                b3RecPlayer_SeekFrame(player, 20);
                assertEquals(20, b3RecPlayer_GetFrame(player));
                assertFalse(player.keyframes.isEmpty());
                assertEquals(seededRegistryCount,
                        player.keyframeRegistry.registryBytes.size());
                assertFalse(b3RecPlayer_HasDiverged(player));
            } finally {
                b3RecPlayer_Destroy(player);
            }
        } finally {
            b3DestroyWorld(world);
            b3DestroyRecording(recording);
            b3DestroyHull(hull);
        }
    }

    @Test
    void stepsOneFrameAndExposesBodiesQueriesAndInfo() {
        b3WorldId source = b3CreateWorld(b3DefaultWorldDef());
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3BodyId seedBody = b3CreateBody(source, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3CreateSphereShape(seedBody, shapeDef, new b3Sphere(new b3Vec3(), 1.0f));
        b3Recording recording = b3CreateRecording(64);
        b3RecPlayer player = null;
        try {
            b3World_StartRecording(source, recording);
            b3QueryFilter filter = b3DefaultQueryFilter();
            filter.id = 42;
            filter.name = "seed-query";
            b3World_OverlapAABB(source,
                    new b3AABB(new b3Vec3(-2, -2, -2), new b3Vec3(2, 2, 2)),
                    filter, (b3ShapeId shapeId, Object context) -> true, null);
            b3World_Step(source, 1.0f / 60.0f, 4);
            b3World_StopRecording(source);

            byte[] data = b3Recording_GetData(recording);
            player = b3RecPlayer_Create(data, data.length, 1);
            assertNotNull(player);
            b3WorldId replayWorld = b3RecPlayer_GetWorldId(player);
            assertTrue(b3World_IsValid(replayWorld));
            int[] createdDebugShapes = { 0 };
            int[] destroyedDebugShapes = { 0 };
            b3RecPlayer_SetDebugShapeCallbacks(player,
                    (b3DebugShape debugShape, Object context) -> {
                        createdDebugShapes[0] += 1;
                        return new Object();
                    },
                    (Object userShape, Object context) -> destroyedDebugShapes[0] += 1, null);
            b3DebugDraw draw = b3DefaultDebugDraw();
            draw.drawShapes = true;
            b3World_Draw(b3RecPlayer_GetWorldId(player), draw, ~0L);
            assertEquals(1, createdDebugShapes[0]);
            assertEquals(replayWorld.index1, b3RecPlayer_GetWorldId(player).index1);
            assertEquals(replayWorld.generation, b3RecPlayer_GetWorldId(player).generation);
            assertEquals(0, b3RecPlayer_GetFrame(player));
            assertEquals(1, b3RecPlayer_GetFrameCount(player));
            assertEquals(1, b3RecPlayer_GetBodyCount(player));
            assertTrue(b3Body_IsValid(b3RecPlayer_GetBodyId(player, 0)));

            b3RecPlayerInfo info = b3RecPlayer_GetInfo(player);
            assertEquals(1, info.frameCount);
            assertEquals(1, info.workerCount);
            assertEquals(Float.floatToRawIntBits(1.0f / 60.0f), Float.floatToRawIntBits(info.timeStep));
            assertEquals(4, info.subStepCount);

            assertTrue(b3RecPlayer_StepFrame(player));
            assertEquals(1, b3RecPlayer_GetFrame(player));
            assertFalse(b3RecPlayer_HasDiverged(player),
                    "replay diverged at frame " + b3RecPlayer_GetDivergeFrame(player));
            assertEquals(-1, b3RecPlayer_GetDivergeFrame(player));
            assertEquals(1, b3RecPlayer_GetFrameQueryCount(player));
            b3RecQueryInfo query = b3RecPlayer_GetFrameQuery(player, 0);
            assertEquals(b3_recQueryOverlapAABB, query.type);
            assertEquals(1, query.hitCount);
            assertEquals(42, query.id);
            assertEquals("seed-query", query.name);
            assertTrue(b3Shape_IsValid(b3RecPlayer_GetFrameQueryHit(player, 0, 0).shape));
            int[] drawnBounds = { 0 };
            String[] drawnLabel = { null };
            b3DebugDraw queryDraw = b3DefaultDebugDraw();
            queryDraw.DrawBoundsFcn = (b3AABB bounds, int color, Object context) -> drawnBounds[0] += 1;
            queryDraw.DrawStringFcn = (b3Pos point, String text, int color,
                    Object context) -> drawnLabel[0] = text;
            b3RecPlayer_DrawFrameQueries(player, queryDraw, -1, 0);
            assertEquals(2, drawnBounds[0]);
            assertEquals("seed-query (42)", drawnLabel[0]);
            b3RecPlayer_DrawFrameQueries(player, queryDraw, 99, 0);
            assertEquals(2, drawnBounds[0]);

            b3RecPlayer_Restart(player);
            assertEquals(0, b3RecPlayer_GetFrame(player));
            assertEquals(0, b3RecPlayer_GetFrameQueryCount(player));
            assertEquals(replayWorld.index1, b3RecPlayer_GetWorldId(player).index1);
            assertEquals(replayWorld.generation, b3RecPlayer_GetWorldId(player).generation);
            b3World_Draw(b3RecPlayer_GetWorldId(player), draw, ~0L);
            assertEquals(1, createdDebugShapes[0]);
            assertEquals(0, destroyedDebugShapes[0]);
            b3RecPlayer_SeekFrame(player, 1);
            assertEquals(1, b3RecPlayer_GetFrame(player));
            assertEquals(1, b3RecPlayer_GetFrameQueryCount(player));

            assertFalse(b3RecPlayer_StepFrame(player));
            assertTrue(b3RecPlayer_IsAtEnd(player));
        } finally {
            if (player != null) {
                b3WorldId replayWorld = b3RecPlayer_GetWorldId(player);
                b3RecPlayer_Destroy(player);
                assertFalse(b3World_IsValid(replayWorld));
            }
            b3DestroyRecording(recording);
            b3DestroyWorld(source);
        }
    }

    @Test
    void keyframesRestoreWorldStateAndBodyOrdinalsAcrossSeeks() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        worldDef.enableSleep = false;
        b3WorldId source = b3CreateWorld(worldDef);
        b3Recording recording = b3CreateRecording(64);
        b3RecPlayer player = null;
        try {
            b3BodyDef seedDef = b3DefaultBodyDef();
            seedDef.type = b3_dynamicBody;
            seedDef.linearVelocity = new b3Vec3(1.0f, 0.0f, 0.0f);
            b3BodyId seed = b3CreateBody(source, seedDef);
            b3CreateSphereShape(seed, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 0.5f));

            b3World_StartRecording(source, recording);
            b3BodyId transientBody = new b3BodyId();
            for (int frame = 1; frame <= 24; ++frame) {
                if (frame == 4) {
                    b3BodyDef transientDef = b3DefaultBodyDef();
                    transientDef.type = b3_dynamicBody;
                    transientDef.position = new b3Pos(3.0f, 0.0f, 0.0f);
                    transientBody = b3CreateBody(source, transientDef);
                    b3CreateSphereShape(transientBody, b3DefaultShapeDef(),
                            new b3Sphere(new b3Vec3(), 0.25f));
                } else if (frame == 11) {
                    b3DestroyBody(transientBody);
                }
                b3World_Step(source, 1.0f / 60.0f, 2);
            }
            b3World_StopRecording(source);

            byte[] data = b3Recording_GetData(recording);
            player = b3RecPlayer_Create(data, data.length, 1);
            assertNotNull(player);
            b3RecPlayer_SetKeyframePolicy(player, 64L * 1024L * 1024L, 2);
            assertEquals(64L * 1024L * 1024L, b3RecPlayer_GetKeyframeBudget(player));
            assertEquals(2, b3RecPlayer_GetKeyframeMinInterval(player));
            assertEquals(2, b3RecPlayer_GetKeyframeInterval(player));

            b3WorldId replayWorld = b3RecPlayer_GetWorldId(player);
            long frame7Hash = 0;
            long frame20Hash = 0;
            while (b3RecPlayer_GetFrame(player) < 24 && b3RecPlayer_StepFrame(player)) {
                if (b3RecPlayer_GetFrame(player) == 7) {
                    frame7Hash = B3WorldPort.getWorldStateHashForTest(replayWorld);
                } else if (b3RecPlayer_GetFrame(player) == 20) {
                    frame20Hash = B3WorldPort.getWorldStateHashForTest(replayWorld);
                }
            }
            assertNotEquals(0, frame7Hash);
            assertNotEquals(0, frame20Hash);
            assertTrue(b3RecPlayer_GetKeyframeBytes(player) > 0);

            b3RecPlayer_SeekFrame(player, 7);
            assertEquals(7, b3RecPlayer_GetFrame(player));
            assertEquals(replayWorld.index1, b3RecPlayer_GetWorldId(player).index1);
            assertEquals(replayWorld.generation, b3RecPlayer_GetWorldId(player).generation);
            assertEquals(frame7Hash, B3WorldPort.getWorldStateHashForTest(replayWorld));
            assertEquals(2, b3RecPlayer_GetBodyCount(player));
            assertTrue(b3Body_IsValid(b3RecPlayer_GetBodyId(player, 0)));
            assertTrue(b3Body_IsValid(b3RecPlayer_GetBodyId(player, 1)));

            b3RecPlayer_SeekFrame(player, 20);
            assertEquals(20, b3RecPlayer_GetFrame(player));
            assertEquals(frame20Hash, B3WorldPort.getWorldStateHashForTest(replayWorld));
            assertEquals(2, b3RecPlayer_GetBodyCount(player));
            assertTrue(b3Body_IsValid(b3RecPlayer_GetBodyId(player, 0)));
            assertFalse(b3Body_IsValid(b3RecPlayer_GetBodyId(player, 1)));
        } finally {
            if (player != null) {
                b3RecPlayer_Destroy(player);
            }
            b3DestroyRecording(recording);
            b3DestroyWorld(source);
        }
    }

    /**
     * Direct port of upstream RecordingTest / KeyframeHandleReuse.
     */
    @Test
    void persistentDebugShapeHandlesSurviveKeyframeScrubbing() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        b3WorldId source = b3CreateWorld(worldDef);
        b3Recording recording = b3CreateRecording(0);
        b3RecPlayer player = null;
        try {
            b3World_SetGravity(source, new b3Vec3(0.0f, -10.0f, 0.0f));

            b3BodyId ground = b3CreateBody(source, b3DefaultBodyDef());
            b3CreateHullShape(ground, b3DefaultShapeDef(),
                    b3MakeBoxHull(20.0f, 1.0f, 20.0f).base);

            int dynamicCount = 5;
            b3HullData box = b3MakeBoxHull(0.5f, 0.5f, 0.5f).base;
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            for (int i = 0; i < dynamicCount; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos(0.0f, 1.0f + 1.1f * i, 0.0f);
                b3BodyId body = b3CreateBody(source, bodyDef);
                b3CreateHullShape(body, shapeDef, box);
            }
            int shapeCount = 1 + dynamicCount;

            for (int i = 0; i < 10; ++i) {
                b3World_Step(source, 1.0f / 60.0f, 4);
            }
            b3World_StartRecording(source, recording);
            int totalFrames = 80;
            for (int i = 0; i < totalFrames; ++i) {
                b3World_Step(source, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(source);
            b3DestroyWorld(source);
            source = new b3WorldId();

            byte[] data = b3Recording_GetData(recording);
            player = b3RecPlayer_Create(data, data.length, 1);
            assertNotNull(player);

            int[] created = { 0 };
            int[] destroyed = { 0 };
            b3RecPlayer_SetDebugShapeCallbacks(player,
                    (b3DebugShape debugShape, Object context) -> {
                        created[0] += 1;
                        return new Object();
                    },
                    (Object userShape, Object context) -> destroyed[0] += 1, null);

            b3DebugDraw draw = b3DefaultDebugDraw();
            draw.drawShapes = true;
            b3RecPlayer_SeekFrame(player, totalFrames);
            b3World_Draw(b3RecPlayer_GetWorldId(player), draw, ~0L);
            assertFalse(b3RecPlayer_HasDiverged(player),
                    "replay diverged at frame " + b3RecPlayer_GetDivergeFrame(player));
            assertEquals(shapeCount, created[0]);

            int createdAfterFirstDraw = created[0];
            for (int target : new int[] { 40, 70, 20, 60, 8, 75 }) {
                b3RecPlayer_SeekFrame(player, target);
                b3World_Draw(b3RecPlayer_GetWorldId(player), draw, ~0L);
            }
            assertEquals(createdAfterFirstDraw, created[0]);
            assertEquals(0, destroyed[0]);

            b3RecPlayer_Destroy(player);
            player = null;
            assertEquals(created[0], destroyed[0]);
        } finally {
            if (player != null) {
                b3RecPlayer_Destroy(player);
            }
            b3DestroyRecording(recording);
            if (b3World_IsValid(source)) {
                b3DestroyWorld(source);
            }
        }
    }
}
