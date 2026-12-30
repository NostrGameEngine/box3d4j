package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_AllowFastRotation;
import static org.ngengine.box3d4j.B3.b3Body_SetSafetyFactor;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreatePlayer;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyPlayer;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrameCount;
import static org.ngengine.box3d4j.B3.b3RecPlayer_HasDiverged;
import static org.ngengine.box3d4j.B3.b3RecPlayer_Restart;
import static org.ngengine.box3d4j.B3.b3RecPlayer_SeekFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_StepFrame;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3World_CollideMover;
import static org.ngengine.box3d4j.B3.b3World_EnableRestitutionPropagation;
import static org.ngengine.box3d4j.B3.b3World_SetIsotropicInertiaTolerance;
import static org.ngengine.box3d4j.B3.b3World_SetRestitutionIterations;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;

final class CurrentRecordingTest {
    @Test
    void nativeRecordingsReplayWithOneWorker() throws Exception {
        verify(1);
    }

    @Test
    void nativeRecordingsReplayWithFourWorkers() throws Exception {
        verify(4);
    }

    private void verify(int workers) throws Exception {
        ByteBuffer fixture;
        try (InputStream resource = getClass().getResourceAsStream("recordings911.bin.gz");
                GZIPInputStream gzip = new GZIPInputStream(resource)) {
            fixture = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        assertEquals(65, fixture.getInt());
        java.util.ArrayList<org.junit.jupiter.api.function.Executable> checks = new java.util.ArrayList<>();
        for (int scene = 0; scene < 65; scene++) {
            assertEquals(scene, fixture.getInt());
            byte[] data = new byte[fixture.getInt()];
            fixture.get(data);
            int index = scene;
            checks.add(() -> verifyData(data, index, workers));
        }
        assertFalse(fixture.hasRemaining());
        assertAll(checks);
    }

    private void verifyData(byte[] data, int scene, int workers) {
        assertEquals(9, ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN).getShort(4));
        assertEquals(11, ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN).getShort(6));
        b3RecPlayer player = b3CreatePlayer(data, data.length, workers);
        assertNotNull(player, "native player scene=" + scene);
        try {
            assertTrue(b3ValidateReplay(data, data.length, workers),
                    "native replay scene=" + scene + " workers=" + workers);
            assertEquals(24, b3RecPlayer_GetFrameCount(player));
            for (int frame = 0; frame < 24; frame++) {
                assertTrue(b3RecPlayer_StepFrame(player), "scene=" + scene + " frame=" + frame);
                assertFalse(b3RecPlayer_HasDiverged(player), "scene=" + scene + " frame=" + frame);
            }
            b3RecPlayer_SeekFrame(player, 7);
            assertEquals(7, b3RecPlayer_GetFrame(player));
            assertFalse(b3RecPlayer_HasDiverged(player));
            b3RecPlayer_Restart(player);
            assertEquals(0, b3RecPlayer_GetFrame(player));
            assertFalse(b3RecPlayer_HasDiverged(player));
        } finally {
            b3DestroyPlayer(player);
        }
    }

    @Test
    void currentCaptureBodyDefinitionsAndMoverPlanePayloadsMatchNative() throws Exception {
        ByteBuffer fixture;
        try (InputStream input = getClass().getResourceAsStream("recordings911.bin.gz");
                GZIPInputStream gzip = new GZIPInputStream(input)) {
            fixture = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        int scenes = fixture.getInt();
        byte[] expected = null;
        for (int scene = 0; scene < scenes; scene++) {
            assertEquals(scene, fixture.getInt());
            byte[] data = new byte[fixture.getInt()];
            fixture.get(data);
            if (scene == 64) {
                expected = data;
            }
        }
        assertNotNull(expected);
        b3WorldDef wd = b3DefaultWorldDef();
        wd.enableSleep = false;
        wd.enableContinuous = false;
        wd.gravity = new b3Vec3(0, -2, 0);
        wd.isotropicInertiaTolerance = 0;
        b3WorldId world = B3.b3CreateWorld(wd);
        b3Recording rec = b3CreateRecording(64);
        try {
            b3BodyDef bd = b3DefaultBodyDef();
            bd.name = "recording-ground";
            b3BodyId ground = b3CreateBody(world, bd);
            b3ShapeDef sd = b3DefaultShapeDef();
            b3CreateSphereShape(ground, sd, new b3Sphere(new b3Vec3(0, -2, 0), 1));
            bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            bd.position = new b3Pos(0, 1, 0);
            bd.safetyFactor = .125f;
            bd.name = "recording-dynamic";
            b3BodyId a = b3CreateBody(world, bd);
            b3CreateSphereShape(a, sd, new b3Sphere(new b3Vec3(.125f, 0, 0), .5f));
            bd.position = new b3Pos(1, 2, 0);
            b3BodyId b = b3CreateBody(world, bd);
            b3CreateSphereShape(b, sd, new b3Sphere(new b3Vec3(-.125f, 0, 0), .25f));
            b3World_Step(world, 1f / 60, 4);
            b3World_StartRecording(world, rec);
            bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            bd.position = new b3Pos(4, 1, 0);
            bd.name = "created-in-journal";
            bd.safetyFactor = 2.5f;
            bd.allowFastRotation = true;
            bd.linearVelocity = new b3Vec3(.1f, .2f, .3f);
            b3BodyId late = b3CreateBody(world, bd);
            b3CreateCapsuleShape(late, sd,
                    new b3Capsule(new b3Vec3(-.25f, 0, 0), new b3Vec3(.25f, 0, 0), .4f));
            b3Body_AllowFastRotation(late, false);
            b3Body_SetSafetyFactor(late, .375f);
            b3World_SetRestitutionIterations(world, 4);
            b3World_EnableRestitutionPropagation(world, true);
            b3World_SetIsotropicInertiaTolerance(world, .125f);
            for (int frame = 0; frame < 24; frame++) {
                b3Capsule mover = new b3Capsule(new b3Vec3(.5f, 1, 0), new b3Vec3(.5f, 1, 0), .625f);
                b3World_CollideMover(world, new b3Pos(), mover, b3DefaultQueryFilter(),
                        (b3ShapeId id, b3PlaneResult[] planes, int count, Object context) -> true, null);
                b3World_Step(world, 1f / 60, 4);
            }
            b3World_StopRecording(world);
            byte[] actual = b3Recording_GetData(rec);
            normalizeWorldHandles(expected);
            normalizeWorldHandles(actual);
            assertArrayEquals(expected, actual, "complete recording 9.11 capture");
        } finally {
            b3DestroyWorld(world);
            b3DestroyRecording(rec);
        }
    }

    private static void normalizeWorldHandles(byte[] data) {
        ByteBuffer bytes = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
        int end = (int) bytes.getLong(32);
        bytes.position(48 + (int) bytes.getLong(24));
        while (bytes.position() < end) {
            int opcode = bytes.get() & 255;
            int size = (bytes.get() & 255) | ((bytes.get() & 255) << 8) | ((bytes.get() & 255) << 16);
            int start = bytes.position();
            switch (opcode) {
                case 0x10:
                    bytes.putInt(start, 0);
                    bytes.putLong(start + size - 8, handleWithoutWorld(bytes.getLong(start + size - 8)));
                    break;
                case 0x41:
                    bytes.putLong(start, handleWithoutWorld(bytes.getLong(start)));
                    bytes.putLong(start + size - 8, handleWithoutWorld(bytes.getLong(start + size - 8)));
                    break;
                case 0x3A:
                case 0x3B:
                    bytes.putLong(start, handleWithoutWorld(bytes.getLong(start)));
                    break;
                case 0xEE:
                    bytes.putInt(start, 0);
                    bytes.position(start + (B3.b3IsDoublePrecision() ? 72 : 60));
                    int groups = bytes.getInt();
                    for (int i = 0; i < groups; i++) {
                        int offset = bytes.position();
                        bytes.putLong(offset, handleWithoutWorld(bytes.getLong()));
                        int planes = bytes.getInt();
                        bytes.position(bytes.position() + 40 * planes + 1);
                    }
                    assertEquals(start + size, bytes.position());
                    break;
                case 0x0E:
                case 0x0F:
                case 0x70:
                case 0x80:
                case 0xF1:
                case 0x01:
                    bytes.putInt(start, 0);
                    break;
                case 0xF2:
                    break;
                default:
                    fail("unexpected fixture opcode=" + opcode);
            }
            bytes.position(start + size);
        }
    }

    private static long handleWithoutWorld(long handle) {
        return handle & 0xffffffff0000ffffL;
    }
}
