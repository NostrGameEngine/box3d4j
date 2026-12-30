package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreatePlayer;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyPlayer;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetKeyframeBytes;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetWorldId;
import static org.ngengine.box3d4j.B3.b3RecPlayer_HasDiverged;
import static org.ngengine.box3d4j.B3.b3RecPlayer_Restart;
import static org.ngengine.box3d4j.B3.b3RecPlayer_SeekFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_SetKeyframePolicy;
import static org.ngengine.box3d4j.B3.b3RecPlayer_StepFrame;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3World_GetSensorEvents;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.function.Executable;

final class CompleteSnapshotTest {
    @Test
    void nativeLifecycleAndGeometrySnapshotsReplayWithOneWorker() throws Exception {
        verify(1);
    }

    @Test
    void nativeLifecycleAndGeometrySnapshotsReplayWithFourWorkers() throws Exception {
        verify(4);
    }

    private void verify(int workers) throws Exception {
        ByteBuffer fixture;
        try (InputStream input = getClass().getResourceAsStream("snapshots-complete.bin.gz");
                GZIPInputStream gzip = new GZIPInputStream(input)) {
            fixture = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        assertEquals(219, fixture.getInt());
        ArrayList<Executable> checks = new ArrayList<>();
        for (int scene = 0; scene < 219; scene++) {
            assertEquals(scene, fixture.getInt());
            byte[] data = new byte[fixture.getInt()];
            fixture.get(data);
            int index = scene;
            checks.add(() -> verifyRecording(data, index, workers));
        }
        assertFalse(fixture.hasRemaining());
        assertAll(checks);
    }

    private void verifyRecording(byte[] data, int scene, int workers) {
        b3RecPlayer player = b3CreatePlayer(data, data.length, workers);
        assertNotNull(player, "native snapshot scene=" + scene + " workers=" + workers);
        try {
            b3RecPlayer_SetKeyframePolicy(player, 16 * 1024 * 1024, 1);
            long initialBytes = b3RecPlayer_GetKeyframeBytes(player);
            for (int frame = 0; frame < 12; frame++) {
                assertTrue(b3RecPlayer_StepFrame(player), "scene=" + scene + " frame=" + frame);
                assertFalse(b3RecPlayer_HasDiverged(player), "scene=" + scene + " frame=" + frame);
                if (scene == 218 && frame == 0) {
                    b3SensorEvents events = b3World_GetSensorEvents(b3RecPlayer_GetWorldId(player));
                    assertEquals(3, events.beginCount);
                    for (int i = 0; i < 3; i++) {
                        assertEquals(3 - i, events.beginEvents[i].sensorShapeId.index1);
                    }
                }
            }
            assertTrue(b3RecPlayer_GetKeyframeBytes(player) > initialBytes,
                    "keyframes captured scene=" + scene);
            b3RecPlayer_SeekFrame(player, 5);
            assertEquals(5, b3RecPlayer_GetFrame(player));
            assertFalse(b3RecPlayer_HasDiverged(player), "seek scene=" + scene);
            while (b3RecPlayer_StepFrame(player)) {
                assertFalse(b3RecPlayer_HasDiverged(player), "continued scene=" + scene);
            }
            b3RecPlayer_Restart(player);
            assertEquals(0, b3RecPlayer_GetFrame(player));
            assertFalse(b3RecPlayer_HasDiverged(player), "restart scene=" + scene);
        } finally {
            b3DestroyPlayer(player);
        }
    }

    @Test
    void captureAfterBodyDeletionPreservesFreeSlotAndReuseGeneration() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId removed = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef def = b3DefaultBodyDef();
            def.type = b3_dynamicBody;
            def.position = new b3Pos(0, 10, 0);
            b3BodyId body = b3CreateBody(world, def);
            b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1));
            b3DestroyBody(removed);
            b3World_Step(world, 1f / 60, 4);
            b3World_StartRecording(world, recording);
            b3BodyId reused = b3CreateBody(world, def);
            assertEquals(removed.index1, reused.index1);
            assertEquals(removed.generation + 1, reused.generation);
            b3World_Step(world, 1f / 60, 4);
            b3DestroyBody(reused);
            b3World_StopRecording(world);
            byte[] data = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(data, data.length, 1));
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }
}
