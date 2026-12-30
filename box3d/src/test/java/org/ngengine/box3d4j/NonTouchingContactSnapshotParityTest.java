package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_Disable;
import static org.ngengine.box3d4j.B3.b3Body_SetAwake;
import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateDistanceJoint;
import static org.ngengine.box3d4j.B3.b3CreateFilterJoint;
import static org.ngengine.box3d4j.B3.b3CreateMotorJoint;
import static org.ngengine.box3d4j.B3.b3CreateParallelJoint;
import static org.ngengine.box3d4j.B3.b3CreatePrismaticJoint;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateSphericalJoint;
import static org.ngengine.box3d4j.B3.b3CreateWeldJoint;
import static org.ngengine.box3d4j.B3.b3CreateWheelJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultFilterJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultMotorJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultParallelJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWeldJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWheelJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3SaveRecordingToFile;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;

final class NonTouchingContactSnapshotParityTest {
    @Test
    void persistentNonTouchingConvexContactSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("contact.snapshot");
        Path recordingFile = out.resolve("contact-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), nativeFile.toString()).directory(root.toFile())
                .redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(2.1f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 1);
            b3CreateSphereShape(staticBody, b3DefaultShapeDef(), sphere);
            b3CreateSphereShape(dynamicBody, b3DefaultShapeDef(), sphere);
            b3BroadPhase broadPhase = B3WorldPort.getBroadPhaseForTest(world);
            assertEquals(1, broadPhase.trees[b3_staticBody].proxyCount);
            assertEquals(1, broadPhase.trees[b3_dynamicBody].proxyCount);
            b3World_Step(world, 0, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void touchingSphereContactManifoldSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("touching-contact.snapshot");
        Path recordingFile = out.resolve("touching-contact-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "touching", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(1.5f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 1);
            b3CreateSphereShape(staticBody, b3DefaultShapeDef(), sphere);
            b3CreateSphereShape(dynamicBody, b3DefaultShapeDef(), sphere);
            b3World_Step(world, 0, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void persistentSphereSensorOverlapSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("sensor.snapshot");
        Path recordingFile = out.resolve("sensor-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "sensor", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(1.5f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.enableSensorEvents = true;
            shapeDef.isSensor = true;
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 1);
            b3CreateSphereShape(staticBody, shapeDef, sphere);
            shapeDef.isSensor = false;
            b3CreateSphereShape(dynamicBody, shapeDef, sphere);
            b3World_Step(world, 0, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void secondStepSphereSensorOverlapSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("sensor-persist.snapshot");
        Path recordingFile = out.resolve("sensor-persist-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "sensor-persist", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(1.5f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.enableSensorEvents = true;
            shapeDef.isSensor = true;
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 1);
            b3CreateSphereShape(staticBody, shapeDef, sphere);
            shapeDef.isSensor = false;
            b3CreateSphereShape(dynamicBody, shapeDef, sphere);
            b3World_Step(world, 0, 1);
            b3World_Step(world, 0, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void endedSphereSensorOverlapSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("sensor-end.snapshot");
        Path recordingFile = out.resolve("sensor-end-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "sensor-end", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(1.5f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.enableSensorEvents = true;
            shapeDef.isSensor = true;
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 1);
            b3CreateSphereShape(staticBody, shapeDef, sphere);
            shapeDef.isSensor = false;
            b3CreateSphereShape(dynamicBody, shapeDef, sphere);
            b3World_Step(world, 0, 1);
            b3Body_SetTransform(dynamicBody, new b3Pos(4, 0, 0), b3Quat_identity);
            b3World_Step(world, 0, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void awakeDistanceJointPodAndGraphSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint.snapshot");
        Path recordingFile = out.resolve("joint-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(1, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.length = 1;
            b3CreateDistanceJoint(world, jointDef);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void customAwakeDistanceJointPodAndGraphSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-custom.snapshot");
        Path recordingFile = out.resolve("joint-custom-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-custom", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(2.4f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.length = 2.25f;
            jointDef.enableSpring = true;
            jointDef.lowerSpringForce = -3.5f;
            jointDef.upperSpringForce = 4.5f;
            jointDef.hertz = 5.5f;
            jointDef.dampingRatio = .45f;
            jointDef.enableLimit = true;
            jointDef.minLength = .75f;
            jointDef.maxLength = 3.25f;
            jointDef.enableMotor = true;
            jointDef.maxMotorForce = 8.25f;
            jointDef.motorSpeed = -.6f;
            b3CreateDistanceJoint(world, jointDef);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void customSleepingDistanceJointSolverSetSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-sleep.snapshot");
        Path recordingFile = out.resolve("joint-sleep-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-sleep", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(2.4f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3Sphere bodySphere = new b3Sphere(new b3Vec3(), .25f);
            b3CreateSphereShape(staticBody, b3DefaultShapeDef(), bodySphere);
            b3CreateSphereShape(dynamicBody, b3DefaultShapeDef(), bodySphere);
            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.length = 2.25f;
            jointDef.enableSpring = true;
            jointDef.lowerSpringForce = -3.5f;
            jointDef.upperSpringForce = 4.5f;
            jointDef.hertz = 5.5f;
            jointDef.dampingRatio = .45f;
            jointDef.enableLimit = true;
            jointDef.minLength = .75f;
            jointDef.maxLength = 3.25f;
            jointDef.enableMotor = true;
            jointDef.maxMotorForce = 8.25f;
            jointDef.motorSpeed = -.6f;
            b3CreateDistanceJoint(world, jointDef);
            b3World_Step(world, 0, 1);
            b3Body_SetAwake(dynamicBody, false);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void customDisabledDistanceJointSolverSetSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-disabled.snapshot");
        Path recordingFile = out.resolve("joint-disabled-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-disabled", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(2.4f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3Sphere bodySphere = new b3Sphere(new b3Vec3(), .25f);
            b3CreateSphereShape(staticBody, b3DefaultShapeDef(), bodySphere);
            b3CreateSphereShape(dynamicBody, b3DefaultShapeDef(), bodySphere);
            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.length = 2.25f;
            jointDef.enableSpring = true;
            jointDef.lowerSpringForce = -3.5f;
            jointDef.upperSpringForce = 4.5f;
            jointDef.hertz = 5.5f;
            jointDef.dampingRatio = .45f;
            jointDef.enableLimit = true;
            jointDef.minLength = .75f;
            jointDef.maxLength = 3.25f;
            jointDef.enableMotor = true;
            jointDef.maxMotorForce = 8.25f;
            jointDef.motorSpeed = -.6f;
            b3CreateDistanceJoint(world, jointDef);
            b3Body_Disable(dynamicBody);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void steppedAwakeDistanceJointRuntimeSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-step.snapshot");
        Path recordingFile = out.resolve("joint-step-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-step", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(1, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3CreateSphereShape(dynamicBody, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .25f));
            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.length = 1;
            b3CreateDistanceJoint(world, jointDef);
            b3World_Step(world, 1f / 60f, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void movingAwakeDistanceJointRuntimeSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-motion.snapshot");
        Path recordingFile = out.resolve("joint-motion-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-motion", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(1.2f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3CreateSphereShape(dynamicBody, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .25f));
            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.length = 1;
            b3CreateDistanceJoint(world, jointDef);
            b3World_Step(world, 1f / 60f, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void multiStepDistanceSpringRuntimeSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-multi.snapshot");
        Path recordingFile = out.resolve("joint-multi-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-multi", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(1.2f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3CreateSphereShape(dynamicBody, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .25f));
            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.length = 1;
            jointDef.enableSpring = true;
            jointDef.hertz = 4;
            jointDef.dampingRatio = .35f;
            jointDef.lowerSpringForce = -100;
            jointDef.upperSpringForce = 100;
            b3CreateDistanceJoint(world, jointDef);
            b3World_Step(world, 1f / 60f, 1);
            b3World_Step(world, 1f / 60f, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void awakeFilterJointPodAndGraphSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-filter.snapshot");
        Path recordingFile = out.resolve("joint-filter-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-filter", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(2.1f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3FilterJointDef jointDef = b3DefaultFilterJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            b3CreateFilterJoint(world, jointDef);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void awakeMotorJointPodAndGraphSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-motor.snapshot");
        Path recordingFile = out.resolve("joint-motor-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-motor", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(2.1f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3MotorJointDef jointDef = b3DefaultMotorJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.linearVelocity = new b3Vec3(1.25f, -2.5f, .75f);
            jointDef.maxVelocityForce = 11.5f;
            jointDef.angularVelocity = new b3Vec3(-.4f, .8f, -1.2f);
            jointDef.maxVelocityTorque = 9.25f;
            jointDef.linearHertz = 3.5f;
            jointDef.linearDampingRatio = .45f;
            jointDef.maxSpringForce = 17.75f;
            jointDef.angularHertz = 4.25f;
            jointDef.angularDampingRatio = .6f;
            jointDef.maxSpringTorque = 13.5f;
            b3CreateMotorJoint(world, jointDef);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void steppedMotorJointRuntimeSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-motor-step.snapshot");
        Path recordingFile = out.resolve("joint-motor-step-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-motor-step", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(1.2f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3CreateSphereShape(dynamicBody, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .25f));
            b3MotorJointDef jointDef = b3DefaultMotorJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.linearVelocity = new b3Vec3(1.25f, -2.5f, .75f);
            jointDef.maxVelocityForce = 11.5f;
            jointDef.angularVelocity = new b3Vec3(-.4f, .8f, -1.2f);
            jointDef.maxVelocityTorque = 9.25f;
            jointDef.linearHertz = 3.5f;
            jointDef.linearDampingRatio = .45f;
            jointDef.maxSpringForce = 17.75f;
            jointDef.angularHertz = 4.25f;
            jointDef.angularDampingRatio = .6f;
            jointDef.maxSpringTorque = 13.5f;
            b3CreateMotorJoint(world, jointDef);
            b3World_Step(world, 1f / 60f, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void awakeParallelJointPodAndGraphSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-parallel.snapshot");
        Path recordingFile = out.resolve("joint-parallel-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-parallel", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(2.1f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3ParallelJointDef jointDef = b3DefaultParallelJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.hertz = 5.25f;
            jointDef.dampingRatio = .55f;
            jointDef.maxTorque = 14.5f;
            b3CreateParallelJoint(world, jointDef);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void steppedParallelJointRuntimeSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-parallel-step.snapshot");
        Path recordingFile = out.resolve("joint-parallel-step-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-parallel-step", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(1.2f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3CreateSphereShape(dynamicBody, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .25f));
            b3ParallelJointDef jointDef = b3DefaultParallelJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.hertz = 5.25f;
            jointDef.dampingRatio = .55f;
            jointDef.maxTorque = 14.5f;
            b3CreateParallelJoint(world, jointDef);
            b3World_Step(world, 1f / 60f, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void awakeWeldJointPodAndGraphSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-weld.snapshot");
        Path recordingFile = out.resolve("joint-weld-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-weld", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(2.1f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3WeldJointDef jointDef = b3DefaultWeldJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.linearHertz = 3.25f;
            jointDef.linearDampingRatio = .4f;
            jointDef.angularHertz = 4.75f;
            jointDef.angularDampingRatio = .7f;
            b3CreateWeldJoint(world, jointDef);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void steppedWeldJointRuntimeSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-weld-step.snapshot");
        Path recordingFile = out.resolve("joint-weld-step-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-weld-step", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(1.2f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3CreateSphereShape(dynamicBody, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .25f));
            b3WeldJointDef jointDef = b3DefaultWeldJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.linearHertz = 3.25f;
            jointDef.linearDampingRatio = .4f;
            jointDef.angularHertz = 4.75f;
            jointDef.angularDampingRatio = .7f;
            b3CreateWeldJoint(world, jointDef);
            b3World_Step(world, 1f / 60f, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void awakeSphericalJointPodAndGraphSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-spherical.snapshot");
        Path recordingFile = out.resolve("joint-spherical-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-spherical", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(2.1f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3SphericalJointDef jointDef = b3DefaultSphericalJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.enableSpring = true;
            jointDef.hertz = 3.25f;
            jointDef.dampingRatio = .45f;
            jointDef.targetRotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, .1f);
            jointDef.enableMotor = true;
            jointDef.maxMotorTorque = 8.5f;
            jointDef.motorVelocity = new b3Vec3(.2f, -.3f, .4f);
            jointDef.enableConeLimit = true;
            jointDef.coneAngle = .4f;
            jointDef.enableTwistLimit = true;
            jointDef.lowerTwistAngle = -.2f;
            jointDef.upperTwistAngle = .25f;
            b3CreateSphericalJoint(world, jointDef);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void steppedSphericalJointRuntimeSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-spherical-step.snapshot");
        Path recordingFile = out.resolve("joint-spherical-step-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-spherical-step", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(1.2f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3CreateSphereShape(dynamicBody, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .25f));
            b3SphericalJointDef jointDef = b3DefaultSphericalJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.enableSpring = true;
            jointDef.hertz = 3.25f;
            jointDef.dampingRatio = .45f;
            jointDef.targetRotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, .1f);
            jointDef.enableMotor = true;
            jointDef.maxMotorTorque = 8.5f;
            jointDef.motorVelocity = new b3Vec3(.2f, -.3f, .4f);
            jointDef.enableConeLimit = true;
            jointDef.coneAngle = .4f;
            jointDef.enableTwistLimit = true;
            jointDef.lowerTwistAngle = -.2f;
            jointDef.upperTwistAngle = .25f;
            b3CreateSphericalJoint(world, jointDef);
            b3World_Step(world, 1f / 60f, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void awakeRevoluteJointPodAndGraphSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-revolute.snapshot");
        Path recordingFile = out.resolve("joint-revolute-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-revolute", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(2.1f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.targetAngle = .15f;
            jointDef.enableSpring = true;
            jointDef.hertz = 3.5f;
            jointDef.dampingRatio = .45f;
            jointDef.enableLimit = true;
            jointDef.lowerAngle = -.25f;
            jointDef.upperAngle = .35f;
            jointDef.enableMotor = true;
            jointDef.maxMotorTorque = 9.5f;
            jointDef.motorSpeed = -.6f;
            b3CreateRevoluteJoint(world, jointDef);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void steppedRevoluteJointRuntimeSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-revolute-step.snapshot");
        Path recordingFile = out.resolve("joint-revolute-step-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-revolute-step", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(1.2f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3CreateSphereShape(dynamicBody, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .25f));
            b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.targetAngle = .15f;
            jointDef.enableSpring = true;
            jointDef.hertz = 3.5f;
            jointDef.dampingRatio = .45f;
            jointDef.enableLimit = true;
            jointDef.lowerAngle = -.25f;
            jointDef.upperAngle = .35f;
            jointDef.enableMotor = true;
            jointDef.maxMotorTorque = 9.5f;
            jointDef.motorSpeed = -.6f;
            b3CreateRevoluteJoint(world, jointDef);
            b3World_Step(world, 1f / 60f, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void awakePrismaticJointPodAndGraphSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-prismatic.snapshot");
        Path recordingFile = out.resolve("joint-prismatic-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-prismatic", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(2.1f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3PrismaticJointDef jointDef = b3DefaultPrismaticJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.enableSpring = true;
            jointDef.hertz = 3.5f;
            jointDef.dampingRatio = .45f;
            jointDef.targetTranslation = .15f;
            jointDef.enableLimit = true;
            jointDef.lowerTranslation = -.25f;
            jointDef.upperTranslation = .35f;
            jointDef.enableMotor = true;
            jointDef.maxMotorForce = 9.5f;
            jointDef.motorSpeed = -.6f;
            b3CreatePrismaticJoint(world, jointDef);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void steppedPrismaticJointRuntimeSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-prismatic-step.snapshot");
        Path recordingFile = out.resolve("joint-prismatic-step-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-prismatic-step", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(1.2f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3CreateSphereShape(dynamicBody, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .25f));
            b3PrismaticJointDef jointDef = b3DefaultPrismaticJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.enableSpring = true;
            jointDef.hertz = 3.5f;
            jointDef.dampingRatio = .45f;
            jointDef.targetTranslation = .15f;
            jointDef.enableLimit = true;
            jointDef.lowerTranslation = -.25f;
            jointDef.upperTranslation = .35f;
            jointDef.enableMotor = true;
            jointDef.maxMotorForce = 9.5f;
            jointDef.motorSpeed = -.6f;
            b3CreatePrismaticJoint(world, jointDef);
            b3World_Step(world, 1f / 60f, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void awakeWheelJointPodAndGraphSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-wheel.snapshot");
        Path recordingFile = out.resolve("joint-wheel-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-wheel", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(2.1f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3WheelJointDef jointDef = b3DefaultWheelJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.enableSuspensionSpring = true;
            jointDef.suspensionHertz = 3.5f;
            jointDef.suspensionDampingRatio = .45f;
            jointDef.enableSuspensionLimit = true;
            jointDef.lowerSuspensionLimit = -.25f;
            jointDef.upperSuspensionLimit = .35f;
            jointDef.enableSpinMotor = true;
            jointDef.maxSpinTorque = 9.5f;
            jointDef.spinSpeed = -.6f;
            jointDef.enableSteering = true;
            jointDef.steeringHertz = 4.25f;
            jointDef.steeringDampingRatio = .55f;
            jointDef.targetSteeringAngle = .15f;
            jointDef.maxSteeringTorque = 7.75f;
            jointDef.enableSteeringLimit = true;
            jointDef.lowerSteeringLimit = -.2f;
            jointDef.upperSteeringLimit = .3f;
            b3CreateWheelJoint(world, jointDef);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void steppedWheelJointRuntimeSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-wheel-step.snapshot");
        Path recordingFile = out.resolve("joint-wheel-step-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-wheel-step", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId staticBody = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(1.2f, 0, 0);
            b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
            b3CreateSphereShape(dynamicBody, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .25f));
            b3WheelJointDef jointDef = b3DefaultWheelJointDef();
            jointDef.base.bodyIdA = staticBody;
            jointDef.base.bodyIdB = dynamicBody;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.enableSuspensionSpring = true;
            jointDef.suspensionHertz = 3.5f;
            jointDef.suspensionDampingRatio = .45f;
            jointDef.enableSuspensionLimit = true;
            jointDef.lowerSuspensionLimit = -.25f;
            jointDef.upperSuspensionLimit = .35f;
            jointDef.enableSpinMotor = true;
            jointDef.maxSpinTorque = 9.5f;
            jointDef.spinSpeed = -.6f;
            jointDef.enableSteering = true;
            jointDef.steeringHertz = 4.25f;
            jointDef.steeringDampingRatio = .55f;
            jointDef.targetSteeringAngle = .15f;
            jointDef.maxSteeringTorque = 7.75f;
            jointDef.enableSteeringLimit = true;
            jointDef.lowerSteeringLimit = -.2f;
            jointDef.upperSteeringLimit = .3f;
            b3CreateWheelJoint(world, jointDef);
            b3World_Step(world, 1f / 60f, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void steppedDynamicPairWheelJointGraphColorSnapshotMatchesNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-wheel-dynamic-step.snapshot");
        Path recordingFile = out.resolve("joint-wheel-dynamic-step-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-wheel-dynamic-step", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyDef bodyDefA = b3DefaultBodyDef();
            bodyDefA.type = b3_dynamicBody;
            bodyDefA.position = new b3Pos(-.8f, 0, 0);
            b3BodyId bodyA = b3CreateBody(world, bodyDefA);
            b3BodyDef bodyDefB = b3DefaultBodyDef();
            bodyDefB.type = b3_dynamicBody;
            bodyDefB.position = new b3Pos(1.2f, 0, 0);
            b3BodyId bodyB = b3CreateBody(world, bodyDefB);
            b3CreateSphereShape(bodyA, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .25f));
            b3CreateSphereShape(bodyB, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .25f));
            b3WheelJointDef jointDef = b3DefaultWheelJointDef();
            jointDef.base.bodyIdA = bodyA;
            jointDef.base.bodyIdB = bodyB;
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(.2f, -.1f, .3f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f));
            jointDef.base.localFrameB = new b3Transform(new b3Vec3(-.4f, .5f, .25f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.35f));
            jointDef.base.forceThreshold = 7.5f;
            jointDef.base.torqueThreshold = 8.5f;
            jointDef.base.constraintHertz = 12.5f;
            jointDef.base.constraintDampingRatio = .65f;
            jointDef.base.drawScale = 1.75f;
            jointDef.base.collideConnected = true;
            jointDef.enableSuspensionSpring = true;
            jointDef.suspensionHertz = 3.5f;
            jointDef.suspensionDampingRatio = .45f;
            jointDef.enableSuspensionLimit = true;
            jointDef.lowerSuspensionLimit = -.25f;
            jointDef.upperSuspensionLimit = .35f;
            jointDef.enableSpinMotor = true;
            jointDef.maxSpinTorque = 9.5f;
            jointDef.spinSpeed = -.6f;
            jointDef.enableSteering = true;
            jointDef.steeringHertz = 4.25f;
            jointDef.steeringDampingRatio = .55f;
            jointDef.targetSteeringAngle = .15f;
            jointDef.maxSteeringTorque = 7.75f;
            jointDef.enableSteeringLimit = true;
            jointDef.lowerSteeringLimit = -.2f;
            jointDef.upperSteeringLimit = .3f;
            b3CreateWheelJoint(world, jointDef);
            b3World_Step(world, 1f / 60f, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void dynamicJointChainUsesMultipleGraphColorsAndReplays() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-colors.snapshot");
        Path recordingFile = out.resolve("joint-colors-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-colors", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyDef bodyDefA = b3DefaultBodyDef();
            bodyDefA.type = b3_dynamicBody;
            bodyDefA.position = new b3Pos(-1.5f, 0, 0);
            b3BodyId bodyA = b3CreateBody(world, bodyDefA);
            b3BodyDef bodyDefB = b3DefaultBodyDef();
            bodyDefB.type = b3_dynamicBody;
            bodyDefB.position = new b3Pos(-.5f, 0, 0);
            b3BodyId bodyB = b3CreateBody(world, bodyDefB);
            b3BodyDef bodyDefC = b3DefaultBodyDef();
            bodyDefC.type = b3_dynamicBody;
            bodyDefC.position = new b3Pos(.5f, 0, 0);
            b3BodyId bodyC = b3CreateBody(world, bodyDefC);
            b3BodyDef bodyDefD = b3DefaultBodyDef();
            bodyDefD.type = b3_dynamicBody;
            bodyDefD.position = new b3Pos(1.5f, 0, 0);
            b3BodyId bodyD = b3CreateBody(world, bodyDefD);
            b3BodyDef fixedDef = b3DefaultBodyDef();
            fixedDef.position = new b3Pos(3, 0, 0);
            b3BodyId fixedBody = b3CreateBody(world, fixedDef);
            b3DistanceJointDef first = b3DefaultDistanceJointDef();
            first.base.bodyIdA = bodyA;
            first.base.bodyIdB = bodyB;
            b3CreateDistanceJoint(world, first);
            b3DistanceJointDef second = b3DefaultDistanceJointDef();
            second.base.bodyIdA = bodyC;
            second.base.bodyIdB = bodyD;
            b3CreateDistanceJoint(world, second);
            b3DistanceJointDef third = b3DefaultDistanceJointDef();
            third.base.bodyIdA = bodyB;
            third.base.bodyIdB = bodyC;
            b3CreateDistanceJoint(world, third);
            b3DistanceJointDef fourth = b3DefaultDistanceJointDef();
            fourth.base.bodyIdA = bodyB;
            fourth.base.bodyIdB = fixedBody;
            b3CreateDistanceJoint(world, fourth);
            b3DistanceJointDef fifth = b3DefaultDistanceJointDef();
            fifth.base.bodyIdA = bodyB;
            fifth.base.bodyIdB = fixedBody;
            b3CreateDistanceJoint(world, fifth);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void jointAndContactShareConstraintGraphColorsAndReplay() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-contact.snapshot");
        Path recordingFile = out.resolve("joint-contact-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-contact", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyDef bodyDefA = b3DefaultBodyDef();
            bodyDefA.type = b3_dynamicBody;
            bodyDefA.position = new b3Pos(-1, 0, 0);
            b3BodyId bodyA = b3CreateBody(world, bodyDefA);
            b3BodyDef bodyDefB = b3DefaultBodyDef();
            bodyDefB.type = b3_dynamicBody;
            b3BodyId bodyB = b3CreateBody(world, bodyDefB);
            b3BodyDef bodyDefC = b3DefaultBodyDef();
            bodyDefC.type = b3_dynamicBody;
            bodyDefC.position = new b3Pos(.4f, 0, 0);
            b3BodyId bodyC = b3CreateBody(world, bodyDefC);
            b3Sphere sphere = new b3Sphere(new b3Vec3(), .25f);
            b3CreateSphereShape(bodyB, b3DefaultShapeDef(), sphere);
            b3CreateSphereShape(bodyC, b3DefaultShapeDef(), sphere);
            b3World_Step(world, 0, 1);
            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.base.bodyIdA = bodyA;
            jointDef.base.bodyIdB = bodyB;
            jointDef.length = 1;
            b3CreateDistanceJoint(world, jointDef);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void interleavedContactsAndJointPreserveGraphAndIslandPools() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-contact-interleaved.snapshot");
        Path recordingFile = out.resolve("joint-contact-interleaved-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-contact-interleaved", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyDef bodyDefA = b3DefaultBodyDef();
            bodyDefA.type = b3_dynamicBody;
            bodyDefA.position = new b3Pos(-1, 0, 0);
            b3BodyId bodyA = b3CreateBody(world, bodyDefA);
            b3BodyDef bodyDefB = b3DefaultBodyDef();
            bodyDefB.type = b3_dynamicBody;
            b3BodyId bodyB = b3CreateBody(world, bodyDefB);
            b3BodyDef bodyDefC = b3DefaultBodyDef();
            bodyDefC.type = b3_dynamicBody;
            bodyDefC.position = new b3Pos(.4f, 0, 0);
            b3BodyId bodyC = b3CreateBody(world, bodyDefC);
            b3BodyDef bodyDefD = b3DefaultBodyDef();
            bodyDefD.type = b3_dynamicBody;
            bodyDefD.position = new b3Pos(2, 0, 0);
            b3BodyId bodyD = b3CreateBody(world, bodyDefD);
            b3BodyDef bodyDefE = b3DefaultBodyDef();
            bodyDefE.type = b3_dynamicBody;
            bodyDefE.position = new b3Pos(2.4f, 0, 0);
            b3BodyId bodyE = b3CreateBody(world, bodyDefE);
            b3Sphere sphere = new b3Sphere(new b3Vec3(), .25f);
            b3CreateSphereShape(bodyB, b3DefaultShapeDef(), sphere);
            b3CreateSphereShape(bodyC, b3DefaultShapeDef(), sphere);
            b3World_Step(world, 0, 1);
            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.base.bodyIdA = bodyA;
            jointDef.base.bodyIdB = bodyB;
            jointDef.length = 1;
            b3CreateDistanceJoint(world, jointDef);
            b3CreateSphereShape(bodyD, b3DefaultShapeDef(), sphere);
            b3CreateSphereShape(bodyE, b3DefaultShapeDef(), sphere);
            b3World_Step(world, 0, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    @Test
    void positiveStepContactAndJointRuntimeSnapshotReplays() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("joint-contact-step.snapshot");
        Path recordingFile = out.resolve("joint-contact-step-seed-java.b3r");
        Path exe = out.resolve("box3d_contact_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), "joint-contact-step", nativeFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyDef bodyDefA = b3DefaultBodyDef();
            bodyDefA.type = b3_dynamicBody;
            bodyDefA.position = new b3Pos(-1, 0, 0);
            b3BodyId bodyA = b3CreateBody(world, bodyDefA);
            b3BodyDef bodyDefB = b3DefaultBodyDef();
            bodyDefB.type = b3_dynamicBody;
            b3BodyId bodyB = b3CreateBody(world, bodyDefB);
            b3BodyDef bodyDefC = b3DefaultBodyDef();
            bodyDefC.type = b3_dynamicBody;
            bodyDefC.position = new b3Pos(.4f, 0, 0);
            b3BodyId bodyC = b3CreateBody(world, bodyDefC);
            b3Sphere sphere = new b3Sphere(new b3Vec3(), .25f);
            b3CreateSphereShape(bodyB, b3DefaultShapeDef(), sphere);
            b3CreateSphereShape(bodyC, b3DefaultShapeDef(), sphere);
            b3World_Step(world, 0, 1);
            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.base.bodyIdA = bodyA;
            jointDef.base.bodyIdB = bodyB;
            jointDef.length = 1;
            b3CreateDistanceJoint(world, jointDef);
            b3World_Step(world, 1f / 60f, 1);
            B3RecordingPort.prepareCapture(recording);
            byte[] javaBytes = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] recordingBytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(recordingBytes, recordingBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", recordingFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    private static Path compiledProbe;

    private static synchronized void compile(Path root, Path exe) throws Exception {
        if (exe.equals(compiledProbe) && Files.isExecutable(exe)) {
            return;
        }
        if (!"simd".equals(System.getProperty("box3d4j.solver", "scalar"))) {
            NativeProbe.compile(root, "box3d_contact_snapshot_probe.c", exe);
            compiledProbe = exe;
            return;
        }
        List<String> cmd = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off"));
        NativeProbe.addPrecisionFlag(cmd);
        cmd.addAll(Arrays.asList("-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(cmd::add);
        }
        cmd.add(root.resolve("tools/parity/box3d_contact_snapshot_probe.c").toString());
        cmd.addAll(Arrays.asList("-pthread", "-lm", "-o", exe.toString()));
        Process p = new ProcessBuilder(cmd).directory(root.toFile()).redirectErrorStream(true).start();
        String text = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, p.waitFor(), text);
        compiledProbe = exe;
    }
}
