package org.box3d4j;

import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateRecording;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultQueryFilter;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyRecording;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Recording_GetData;
import static org.box3d4j.B3.b3SaveRecordingToFile;
import static org.box3d4j.B3.b3ValidateReplay;
import static org.box3d4j.B3.b3World_CastMover;
import static org.box3d4j.B3.b3World_CastRay;
import static org.box3d4j.B3.b3World_CastRayClosest;
import static org.box3d4j.B3.b3World_CastShape;
import static org.box3d4j.B3.b3World_CollideMover;
import static org.box3d4j.B3.b3World_OverlapAABB;
import static org.box3d4j.B3.b3World_OverlapShape;
import static org.box3d4j.B3.b3World_StartRecording;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3World_StopRecording;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.box3d4j.B3.b3_kinematicBody;
import static org.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;

final class QueryRecordingParityTest {
    @Test
    void completeQueryManifestMatchesNativeAndReplaysBothWays() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Files.createDirectories(out);
        Path nativeFile = out.resolve("query-native.b3r");
        Path javaFile = out.resolve("query-java.b3r");
        Path exe = out.resolve("box3d_query_recording_probe");
        compile(root, exe);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        Process process = new ProcessBuilder(exe.toString(), nativeFile.toString(),
                Integer.toString(world.index1), Integer.toString(world.generation)).directory(root.toFile())
                .redirectErrorStream(true).start();
        String generated = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), generated);
        b3Recording recording = b3CreateRecording(64);
        try {
            sphere(world, b3_staticBody, 0, 1, 1, 11);
            sphere(world, b3_kinematicBody, 4, 1, 2, 22);
            sphere(world, b3_dynamicBody, 8, 1, 4, 33);
            b3World_StartRecording(world, recording);
            b3QueryFilter filter = b3DefaultQueryFilter();
            filter.id = 0x1122334455667788L;
            filter.name = "query-aabb-tagged";
            b3World_OverlapAABB(world, new b3AABB(new b3Vec3(-2, -2, -2), new b3Vec3(10, 2, 2)), filter,
                    (b3ShapeId id, Object c) -> true, null);
            filter = b3DefaultQueryFilter();
            b3ShapeProxy overlapProxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3() }, 1, 1.25f);
            b3World_OverlapShape(world, new b3Pos(4, 0, 0), overlapProxy, filter,
                    (b3ShapeId id, Object c) -> true, null);
            b3World_CastRay(world, new b3Pos(-3, 0, 0), new b3Vec3(15, 0, 0), filter,
                    (b3ShapeId id, b3Pos p, b3Vec3 n, float f, long m, int t, int ch, Object c) -> 1.0f,
                    null);
            b3ShapeProxy castProxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3() }, 1, .25f);
            b3World_CastShape(world, new b3Pos(-3, 0, 0), castProxy, new b3Vec3(15, 0, 0), filter,
                    (b3ShapeId id, b3Pos p, b3Vec3 n, float f, long m, int t, int ch, Object c) -> 1.0f,
                    null);
            b3World_CastRayClosest(world, new b3Pos(-3, 0, 0), new b3Vec3(15, 0, 0), filter);
            b3Capsule castMover = new b3Capsule(new b3Vec3(0, -.2f, 0), new b3Vec3(0, .2f, 0), .25f);
            b3World_CastMover(world, new b3Pos(-3, 0, 0), castMover, new b3Vec3(15, 0, 0), filter,
                    (b3ShapeId id, Object c) -> true, null);
            b3Capsule collideMover = new b3Capsule(new b3Vec3(-.5f, 0, 0), new b3Vec3(.5f, 0, 0), .5f);
            b3World_CollideMover(world, new b3Pos(), collideMover, filter,
                    (b3ShapeId id, b3PlaneResult[] planes, int count, Object c) -> true,
                    null);
            b3World_Step(world, 0, 1);
            b3World_StopRecording(world);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            byte[] javaBytes = b3Recording_GetData(recording);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            byte[] corrupt = javaBytes.clone();
            int cursor = 48 + (int) u64(corrupt, 24);
            int registry = (int) u64(corrupt, 32);
            while (cursor < registry) {
                int opcode = corrupt[cursor] & 255;
                int size = (corrupt[cursor + 1] & 255) | (corrupt[cursor + 2] & 255) << 8
                        | (corrupt[cursor + 3] & 255) << 16;
                if (opcode == 0xE8) {
                    corrupt[cursor + 4 + 48] ^= 1;
                    break;
                }
                cursor += 4 + size;
            }
            assertFalse(b3ValidateReplay(corrupt, corrupt.length, 1));
            assertTrue(b3ValidateReplay(nativeBytes, nativeBytes.length, 1));
            assertTrue(b3ValidateReplay(javaBytes, javaBytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, javaFile.toString()));
            process = new ProcessBuilder(exe.toString(), "validate", javaFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8)
                    .trim();
            assertEquals(0, process.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    private static void sphere(b3WorldId w, int type, float x, float radius, long category, long material) {
        b3BodyDef bd = b3DefaultBodyDef();
        bd.type = type;
        bd.position = new b3Pos(x, 0, 0);
        b3BodyId b = b3CreateBody(w, bd);
        b3ShapeDef sd = b3DefaultShapeDef();
        sd.filter.categoryBits = category;
        sd.baseMaterial.userMaterialId = material;
        b3CreateSphereShape(b, sd, new b3Sphere(new b3Vec3(), radius));
    }

    private static long u64(byte[] data, int offset) {
        long value = 0;
        for (int i = 0; i < 8; ++i) {
            value |= (long) (data[offset + i] & 255) << (8 * i);
        }
        return value;
    }

    private static void compile(Path root, Path executable) throws Exception {
        List<String> command = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off",
                "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_query_recording_probe.c").toString());
        command.addAll(Arrays.asList("-pthread", "-lm", "-o", executable.toString()));
        Process process = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), text);
    }
}
