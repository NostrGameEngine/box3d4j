package org.ngengine.box3d4j;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;

/**
 * Checks the native 9.11 command stream and snapshot 12 before creation, before stepping
 * and after one and two steps to cover warm starts and recycled contacts.
 */
final class Recording911ParityTest {
    private static byte[] nativeProbe(String... arguments) throws IOException, InterruptedException {
        Path root = Path.of("").toRealPath();
        Path output = Files.createDirectories(root.resolve("build/mixed/parity"));
        Path probe = output.resolve("box3d_recording911_probe");
        NativeProbe.compile(root, "box3d_recording911_probe.c", probe);
        List<String> command = new ArrayList<>();
        command.add(probe.toString());
        command.addAll(List.of(arguments));
        Process process = new ProcessBuilder(command).redirectError(ProcessBuilder.Redirect.INHERIT).start();
        byte[] data = process.getInputStream().readAllBytes();
        assertEquals(0, process.waitFor());
        return data;
    }

    @Test
    void replayNativeAndCompareCapture() throws IOException, InterruptedException {
        ByteBuffer fixture;
        if (B3.b3IsDoublePrecision()) {
            fixture = ByteBuffer.wrap(nativeProbe()).order(ByteOrder.LITTLE_ENDIAN);
        } else {
            try (InputStream input = getClass().getResourceAsStream("recordings911-804557e.bin.gz");
                    GZIPInputStream gzip = new GZIPInputStream(input)) {
                fixture = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
            }
        }
        for (int scene = 0; scene < 68; ++scene) {
            byte[] expected = new byte[fixture.getInt()];
            fixture.get(expected);
            String label = "scene " + scene;
            byte[] actual = capture(scene / 17, scene % 17, null);
            assertTrue(B3.b3ValidateReplay(expected, expected.length, 1), "native " + label);
            assertTrue(B3.b3ValidateReplay(actual, actual.length, 1), "Java " + label);
            verifySeek(expected, label);
            normalizeWorldIds(expected);
            normalizeWorldIds(actual);
            assertArrayEquals(expected, actual, label);
        }
        assertEquals(0, fixture.remaining());
    }

    private static void verifySeek(byte[] recording, String label) {
        b3RecPlayer player = B3.b3CreatePlayer(recording, recording.length, 2);
        try {
            B3.b3RecPlayer_SetKeyframePolicy(player, 1 << 20, 1);
            B3.b3RecPlayer_SeekFrame(player, 6);
            assertTrue(B3.b3RecPlayer_GetKeyframeBytes(player) > 0, label);
            B3.b3RecPlayer_SeekFrame(player, 2);
            assertEquals(2, B3.b3RecPlayer_GetFrame(player), label);
            B3.b3RecPlayer_SeekFrame(player, 8);
            assertEquals(8, B3.b3RecPlayer_GetFrame(player), label);
            assertFalse(B3.b3RecPlayer_HasDiverged(player), label);
        } finally {
            B3.b3DestroyPlayer(player);
        }
    }

    // Each process allocates a different generation for its world slot. Check the
    // consistency of all world references before comparing the rest of the stream.
    private static void normalizeWorldIds(byte[] recording) {
        ByteBuffer data = ByteBuffer.wrap(recording).order(ByteOrder.LITTLE_ENDIAN);
        int start = Math.toIntExact(48 + data.getLong(24));
        int end = Math.toIntExact(data.getLong(32));
        int world = data.getInt(start + 4);
        int offset = start;
        while (offset < end) {
            int header = data.getInt(offset);
            switch (header & 255) {
                case 0x01:
                case 0x10:
                case 0x80:
                case 0x81:
                case 0x84:
                case 0x8B:
                case 0x8E:
                case 0x90:
                case 0x91:
                case 0x92:
                case 0x93:
                case 0x94:
                case 0x95:
                case 0x96:
                case 0x97:
                case 0x98:
                case 0xF1:
                    assertEquals(world, data.getInt(offset + 4));
                    data.putInt(offset + 4, 0);
                    break;
                default:
                    break;
            }
            offset += 4 + (header >>> 8);
        }
        assertEquals(end, offset);
    }

    @Test
    void extendedJointDebugDrawMatchesNativeCallbacks() throws IOException, InterruptedException {
        List<String> expected = B3.b3IsDoublePrecision()
                ? List.of(new String(nativeProbe("--draw"), StandardCharsets.UTF_8).trim().split("\\R"))
                : Files.readAllLines(Path.of("tools/parity/box3d_joint_draw_804557e.txt"));
        List<String> actual = new ArrayList<>();
        b3DebugDraw draw = B3.b3DefaultDebugDraw();
        draw.drawJoints = true;
        draw.drawJointExtras = true;
        draw.jointScale = 1.25f;
        draw.forceScale = 0.02f;
        draw.DrawSegmentFcn = (b3Pos a, b3Pos b, int color, Object ctx) ->
                actual.add(String.format(Locale.ROOT, "s %06x %s %s", color, position(a), position(b)));
        draw.DrawPointFcn = (b3Pos a, float size, int color, Object ctx) ->
                actual.add(String.format(Locale.ROOT, "p %06x %s %08x", color, position(a),
                        Float.floatToRawIntBits(size)));
        draw.DrawStringFcn = (b3Pos a, String text, int color, Object ctx) ->
                actual.add(String.format(Locale.ROOT, "t %06x %s %s", color, position(a), text));
        for (int kind = 0; kind < 4; ++kind) {
            capture(0, kind, draw);
        }
        assertEquals(expected.size(), actual.size());
        for (int i = 0; i < expected.size(); ++i) {
            assertEquals(expected.get(i), actual.get(i), "callback " + i);
        }
    }

    private static String position(b3Pos p) {
        return String.format(Locale.ROOT, "%08x %08x %08x", Float.floatToRawIntBits((float) p.x),
                Float.floatToRawIntBits((float) p.y), Float.floatToRawIntBits((float) p.z));
    }

    private static byte[] capture(int seed, int kind, b3DebugDraw draw) {
        b3WorldDef wd = B3.b3DefaultWorldDef();
        b3WorldId world = B3.b3CreateWorld(wd);
        b3Recording rec = B3.b3CreateRecording(0);
        try {
            if (seed == 0) {
                B3.b3World_StartRecording(world, rec);
            }
            b3BodyId ground = B3.b3CreateBody(world, B3.b3DefaultBodyDef());
            b3ShapeDef shapeDef = B3.b3DefaultShapeDef();
            b3Vec3 scale = new b3Vec3(1, 1, 1);
            if (kind == 16) {
                b3CompoundMeshDef child = new b3CompoundMeshDef();
                child.meshData = B3.b3CreateGridMesh(3, 3, 1, 1, true);
                child.materials = new b3SurfaceMaterial[] { B3.b3DefaultSurfaceMaterial() };
                child.materialCount = 1;
                b3CompoundDef def = new b3CompoundDef();
                def.meshes = new b3CompoundMeshDef[] { child };
                def.meshCount = 1;
                B3.b3CreateBakedCompoundShape(ground, shapeDef, B3.b3CreateCompound(def));
            }
            if (kind == 7) {
                B3.b3CreateMeshShape(ground, shapeDef, B3.b3CreateGridMesh(3, 3, 1, 1, true), scale);
            }
            if (kind == 8) {
                B3.b3CreateHeightFieldShape(ground, shapeDef, B3.b3CreateGrid(4, 5, scale, false));
            }
            b3BodyDef bd = B3.b3DefaultBodyDef();
            bd.type = B3.b3_dynamicBody;
            bd.position.y = kind == 7 || kind == 8 || kind == 16 ? 0.499f : 1;
            bd.fixedRotation = kind == 6;
            b3BodyId body = B3.b3CreateBody(world, bd);
            b3ShapeId shape = B3.b3CreateSphereShape(body, shapeDef, new b3Sphere(new b3Vec3(), 0.5f));
            joint(world, kind, ground, body);
            for (int step = 1; step < seed; ++step) {
                B3.b3World_Step(world, 1.0f / 60, 4);
            }
            if (seed != 0) {
                B3.b3World_StartRecording(world, rec);
            }
            B3.b3World_Step(world, 1.0f / 60, 4);
            if (kind == 6) {
                B3.b3Body_SetFixedRotation(body, false);
                B3.b3Shape_ApplyWind(shape, new b3Vec3(2, 1, 0), 0.2f, 0.1f, true);
                B3.b3Shape_ApplyBuoyancy(shape, new b3Vec3(0, 1, 0), new b3Pos(0, 1, 0), 1,
                        new b3Vec3(0, 0, 1), 0.25f, 0.5f, true);
            }
            for (int i = 0; i < 7; ++i) {
                B3.b3World_Step(world, 1.0f / 60, 4);
            }
            B3.b3World_StopRecording(world);
            if (draw != null) {
                B3.b3World_Draw(world, draw, -1L);
            }
            return B3.b3Recording_GetData(rec);
        } finally {
            B3.b3DestroyRecording(rec);
            B3.b3DestroyWorld(world);
        }
    }

    private static void joint(b3WorldId world, int kind, b3BodyId ground, b3BodyId body) {
        b3JointDef base = B3.b3DefaultMoverJointDef().base;
        base.bodyIdA = ground;
        base.bodyIdB = body;
        switch (kind) {
            case 0: {
                b3MoverJointDef d = B3.b3DefaultMoverJointDef();
                d.base = base;
                b3JointId id = B3.b3CreateMoverJoint(world, d);
                B3.b3MoverJoint_SetLinearVelocity(id, new b3Vec3(1, 0, 2));
                B3.b3MoverJoint_SetMaxVelocityForce(id, 12);
                break;
            }
            case 1: {
                b3PogoJointDef d = B3.b3DefaultPogoJointDef();
                d.base = base;
                b3JointId id = B3.b3CreatePogoJoint(world, d);
                B3.b3PogoJoint_SetNormal(id, new b3Vec3(0, 1, 0));
                B3.b3PogoJoint_SetNormal(id, new b3Vec3(0.6f, 0.8f, 0));
                B3.b3PogoJoint_SetRestLength(id, 1.25f);
                B3.b3PogoJoint_SetRestLength(id, 1.25f);
                B3.b3PogoJoint_SetSpringHertz(id, 4);
                B3.b3PogoJoint_SetSpringDampingRatio(id, 0.6f);
                B3.b3PogoJoint_SetMaxTensionForce(id, 15);
                B3.b3PogoJoint_SetMaxCompressionForce(id, 12);
                break;
            }
            case 2: {
                b3MotionLockJointDef d = B3.b3DefaultMotionLockJointDef();
                d.base = base;
                b3JointId id = B3.b3CreateMotionLockJoint(world, d);
                B3.b3MotionLockJoint_EnableLinearLock(id, 0, true);
                B3.b3MotionLockJoint_EnableAngularLock(id, true);
                break;
            }
            case 3: {
                b3TireJointDef d = B3.b3DefaultTireJointDef();
                d.base = base;
                b3JointId id = B3.b3CreateTireJoint(world, d);
                B3.b3TireJoint_SetContact(id, new b3Vec3(0.25f, 0, 0), new b3Vec3(0, 1, 0));
                B3.b3TireJoint_SetContact(id, new b3Vec3(0.25f, 0, 0), new b3Vec3(0, 1, 0));
                B3.b3TireJoint_SetBrakeForce(id, 5);
                B3.b3TireJoint_SetBrakeForce(id, 5);
                break;
            }
            case 4: {
                b3RevoluteJointDef d = B3.b3DefaultRevoluteJointDef();
                d.base = base;
                d.enableSpring = true;
                d.maxSpringTorque = 3;
                b3JointId id = B3.b3CreateRevoluteJoint(world, d);
                B3.b3RevoluteJoint_SetMaxSpringTorque(id, 1.5f);
                break;
            }
            case 5: {
                b3SphericalJointDef d = B3.b3DefaultSphericalJointDef();
                d.base = base;
                d.enableMotor = true;
                d.motorVelocity = new b3Vec3(1, 2, 3);
                d.maxMotorTorque = 1;
                B3.b3CreateSphericalJoint(world, d);
                break;
            }
            case 9: {
                b3DistanceJointDef d = B3.b3DefaultDistanceJointDef();
                d.base = base;
                B3.b3CreateDistanceJoint(world, d);
                break;
            }
            case 10: {
                b3FilterJointDef d = B3.b3DefaultFilterJointDef();
                d.base = base;
                B3.b3CreateFilterJoint(world, d);
                break;
            }
            case 11: {
                b3MotorJointDef d = B3.b3DefaultMotorJointDef();
                d.base = base;
                B3.b3CreateMotorJoint(world, d);
                break;
            }
            case 12: {
                b3ParallelJointDef d = B3.b3DefaultParallelJointDef();
                d.base = base;
                B3.b3CreateParallelJoint(world, d);
                break;
            }
            case 13: {
                b3PrismaticJointDef d = B3.b3DefaultPrismaticJointDef();
                d.base = base;
                B3.b3CreatePrismaticJoint(world, d);
                break;
            }
            case 14: {
                b3WeldJointDef d = B3.b3DefaultWeldJointDef();
                d.base = base;
                B3.b3CreateWeldJoint(world, d);
                break;
            }
            case 15: {
                b3WheelJointDef d = B3.b3DefaultWheelJointDef();
                d.base = base;
                B3.b3CreateWheelJoint(world, d);
                break;
            }
            default:
                break;
        }
    }
}
