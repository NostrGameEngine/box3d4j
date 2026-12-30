package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;

final class CurrentSnapshotTest {
    @Test
    void nativeSnapshot12ImagesMatchWithOneWorker() throws Exception {
        verify(1);
    }

    @Test
    void nativeSnapshot12ImagesMatchWithFourWorkers() throws Exception {
        verify(4);
    }

    private void verify(int workers) throws Exception {
        ByteBuffer fixture;
        try (InputStream input = getClass().getResourceAsStream("snapshots12.bin.gz");
                GZIPInputStream gzip = new GZIPInputStream(input)) {
            fixture = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        assertEquals(10, fixture.getInt());
        for (int scene = 0; scene < 10; scene++) {
            assertEquals(scene, fixture.getInt());
            byte[] expected = new byte[fixture.getInt()];
            fixture.get(expected);
            b3WorldDef wd = b3DefaultWorldDef();
            wd.gravity = new b3Vec3();
            wd.enableSleep = false;
            wd.enableContinuous = false;
            wd.workerCount = workers;
            if (scene % 2 != 0) {
                wd.restitutionIterations = 5;
                wd.enableRestitutionPropagation = true;
                wd.isotropicInertiaTolerance = .75f;
            }
            b3WorldId world = B3.b3CreateWorld(wd);
            b3Recording recording = b3CreateRecording(64);
            try {
                if (scene >= 2) {
                    b3BodyDef bd = b3DefaultBodyDef();
                    bd.position = new b3Pos(.125f, -.25f, .375f);
                    bd.name = "static-snapshot";
                    bd.allowFastRotation = true;
                    bd.safetyFactor = .125f;
                    b3BodyId ground = b3CreateBody(world, bd);
                    b3ShapeDef sd = b3DefaultShapeDef();
                    sd.enableSensorEvents = true;
                    if (scene >= 4) {
                        sd.isSensor = scene == 7;
                        b3CreateSphereShape(ground, sd, new b3Sphere(new b3Vec3(.125f, 0, -.25f), .75f));
                        sd.isSensor = false;
                    }
                    if (scene >= 3) {
                        bd = b3DefaultBodyDef();
                        bd.type = b3_dynamicBody;
                        bd.position = new b3Pos(.625f, .5f, .375f);
                        bd.name = "dynamic-snapshot";
                        bd.safetyFactor = 2;
                        b3BodyId body = b3CreateBody(world, bd);
                        if (scene >= 4) {
                            if (scene == 8) {
                                b3CreateCapsuleShape(body, sd,
                                        new b3Capsule(new b3Vec3(-.25f, 0, 0), new b3Vec3(.25f, 0, 0), .5f));
                            } else if (scene == 9) {
                                b3CreateHullShape(body, sd, b3MakeBoxHull(.5f, .25f, .375f).base);
                            } else {
                                b3CreateSphereShape(body, sd,
                                        new b3Sphere(new b3Vec3(-.125f, .125f, 0), .5f));
                            }
                        }
                    }
                }
                if (scene == 5 || scene == 7) {
                    b3World_Step(world, 0, 1);
                }
                if (scene == 6 || scene == 8 || scene == 9) {
                    b3World_Step(world, 1f / 60, 4);
                }
                byte[] actual = B3WorldPort.getRecordingSnapshotForTest(world, recording);
                assertArrayEquals(expected, actual, "snapshot scene=" + scene + " workerCount=" + workers);
                assertEquals(12, ByteBuffer.wrap(actual).order(ByteOrder.LITTLE_ENDIAN).getInt(4));
                int registry = fixture.getInt();
                assertEquals(registry, recording.registryBytes.size());
                for (int i = 0; i < registry; i++) {
                    assertEquals(fixture.getInt(), recording.registryKinds.get(i));
                    byte[] blob = new byte[fixture.getInt()];
                    fixture.get(blob);
                    assertArrayEquals(blob, recording.registryBytes.get(i),
                            "snapshot registry scene=" + scene);
                }
                b3World_StartRecording(world, recording);
                b3World_StopRecording(world);
                byte[] journal = b3Recording_GetData(recording);
                B3RecordingPort.ReplaySession session = B3RecordingPort.createReplaySession(journal,
                        journal.length, workers, null, null, null);
                assertNotNull(session, "restore native snapshot scene=" + scene);
                try {
                    b3Recording registryCopy = B3RecordingPort.createKeyframeRegistry(session);
                    try {
                        assertArrayEquals(expected,
                                B3WorldPort.getRecordingSnapshotForTest(session.worldId, registryCopy),
                                "restored image scene=" + scene);
                        assertTrue(B3RecordingPort.restartReplaySession(session, workers, null, null, null),
                                "restart scene=" + scene);
                        assertArrayEquals(expected,
                                B3WorldPort.getRecordingSnapshotForTest(session.worldId, registryCopy),
                                "restarted image scene=" + scene);
                        assertTrue(B3RecordingPort.restoreReplayKeyframe(session, expected, session.headerEnd,
                                false, workers, null, null, null), "keyframe scene=" + scene);
                        assertArrayEquals(expected,
                                B3WorldPort.getRecordingSnapshotForTest(session.worldId, registryCopy),
                                "keyframe image scene=" + scene);
                    } finally {
                        b3DestroyRecording(registryCopy);
                    }
                    while (!session.destroyed) {
                        assertTrue(B3RecordingPort.dispatchReplayOne(session));
                    }
                    assertFalse(session.diverged, "journal scene=" + scene);
                } finally {
                    B3RecordingPort.destroyReplaySession(session);
                }
            } finally {
                b3DestroyWorld(world);
                b3DestroyRecording(recording);
            }
        }
        assertFalse(fixture.hasRemaining());
    }
}
