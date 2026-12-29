package org.box3d4j;

import static org.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3Body_GetPosition;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateCapsuleShape;
import static org.box3d4j.B3.b3CreateRecording;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultFilter;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyRecording;
import static org.box3d4j.B3.b3DestroyShape;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Recording_GetData;
import static org.box3d4j.B3.b3SaveRecordingToFile;
import static org.box3d4j.B3.b3Shape_ApplyWind;
import static org.box3d4j.B3.b3Shape_EnableContactEvents;
import static org.box3d4j.B3.b3Shape_EnableHitEvents;
import static org.box3d4j.B3.b3Shape_EnablePreSolveEvents;
import static org.box3d4j.B3.b3Shape_EnableSensorEvents;
import static org.box3d4j.B3.b3Shape_SetCapsule;
import static org.box3d4j.B3.b3Shape_SetDensity;
import static org.box3d4j.B3.b3Shape_SetFilter;
import static org.box3d4j.B3.b3Shape_SetFriction;
import static org.box3d4j.B3.b3Shape_SetRestitution;
import static org.box3d4j.B3.b3Shape_SetSphere;
import static org.box3d4j.B3.b3Shape_SetSurfaceMaterial;
import static org.box3d4j.B3.b3ValidateReplay;
import static org.box3d4j.B3.b3World_StartRecording;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3World_StopRecording;
import static org.box3d4j.B3.b3_dynamicBody;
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
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class ShapeMutatorRecordingParityTest {
    @Test
    void supportedShapeMutationJournalMatchesNativeAndReplaysBothWays() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path nativeFile = output.resolve("shape-mutator-native.b3r");
        Path javaFile = output.resolve("shape-mutator-java.b3r");
        Path executable = output.resolve("box3d_shape_mutator_recording_probe");
        Files.createDirectories(output);
        compile(root, executable);

        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        Process process = new ProcessBuilder(executable.toString(), nativeFile.toString(),
                Integer.toString(world.index1), Integer.toString(world.generation))
                .directory(root.toFile()).redirectErrorStream(true).start();
        String generated = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), generated);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.linearVelocity = new b3Vec3(1.0f, -2.0f, 0.5f);
        bodyDef.angularVelocity = new b3Vec3(0.0f, 0.0f, 1.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 2.0f;
        b3ShapeId shape = b3CreateSphereShape(body, shapeDef,
                new b3Sphere(new b3Vec3(0.5f, 0.0f, 0.0f), 0.75f));
        b3ShapeId capsuleShape = b3CreateCapsuleShape(body, shapeDef,
                new b3Capsule(new b3Vec3(-0.5f, -0.25f, 0.1f),
                        new b3Vec3(0.25f, 0.75f, -0.2f), 0.3f));
        b3ShapeId sacrificial = b3CreateSphereShape(body, shapeDef,
                new b3Sphere(new b3Vec3(-0.25f, 0.5f, 0.0f), 0.25f));
        b3Recording recording = b3CreateRecording(64);
        try {
            b3World_StartRecording(world, recording);
            mutateShape(shape, capsuleShape, sacrificial);
            b3World_Step(world, 1.0f / 60.0f, 2);
            b3World_StopRecording(world);

            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            byte[] javaBytes = b3Recording_GetData(recording);
            b3Pos position = b3Body_GetPosition(body);
            b3Vec3 linearVelocity = b3Body_GetLinearVelocity(body);
            b3Vec3 angularVelocity = b3Body_GetAngularVelocity(body);
            String javaSummary = String.format(Locale.ROOT,
                    "%d pose %08x %08x %08x linear %08x %08x %08x angular %08x %08x %08x",
                    javaBytes.length, bits(position.x), bits(position.y), bits(position.z),
                    bits(linearVelocity.x), bits(linearVelocity.y), bits(linearVelocity.z),
                    bits(angularVelocity.x), bits(angularVelocity.y), bits(angularVelocity.z));
            assertEquals(generated, javaSummary);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            assertTrue(b3ValidateReplay(nativeBytes, nativeBytes.length, 1), "native bytes");
            assertTrue(b3ValidateReplay(javaBytes, javaBytes.length, 1), "java bytes");

            assertTrue(b3SaveRecordingToFile(recording, javaFile.toString()));
            process = new ProcessBuilder(executable.toString(), "validate", javaFile.toString())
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

    private static void mutateShape(b3ShapeId shape, b3ShapeId capsuleShape, b3ShapeId sacrificial) {
        b3Shape_SetDensity(shape, 2.0f, true);
        b3Shape_SetDensity(shape, 3.0f, true);
        b3Shape_SetFriction(shape, 0.35f);
        b3Shape_SetRestitution(shape, 0.45f);

        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        material.friction = 0.6f;
        material.restitution = 0.2f;
        material.rollingResistance = 0.1f;
        material.tangentVelocity = new b3Vec3(1.0f, -2.0f, 3.0f);
        material.userMaterialId = 0x1122334455667788L;
        material.customColor = 0xAABBCCDD;
        b3Shape_SetSurfaceMaterial(shape, material);

        b3Filter filter = b3DefaultFilter();
        b3Shape_SetFilter(shape, filter, false);
        filter.categoryBits = 0x0123456789ABCDEFL;
        filter.maskBits = 0xFEDCBA9876543210L;
        filter.groupIndex = -7;
        b3Shape_SetFilter(shape, filter, true);

        b3Shape_EnableSensorEvents(shape, true);
        b3Shape_EnableContactEvents(shape, true);
        b3Shape_EnablePreSolveEvents(shape, true);
        b3Shape_EnableHitEvents(shape, true);
        b3Shape_SetSphere(capsuleShape,
                new b3Sphere(new b3Vec3(-0.4f, 0.1f, 0.2f), 0.6f));
        b3Shape_SetCapsule(shape, new b3Capsule(new b3Vec3(0.1f, -0.5f, 0.0f),
                new b3Vec3(0.9f, 0.25f, 0.4f), 0.2f));
        b3DestroyShape(sacrificial, true);
        b3Shape_ApplyWind(capsuleShape, new b3Vec3(3.0f, -1.0f, 2.0f), 0.8f, 0.25f, 12.0f, true);
        b3Shape_ApplyWind(shape, new b3Vec3(-2.0f, 4.0f, 0.5f), 0.65f, 0.4f, 9.0f, true);
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static void compile(Path root, Path executable) throws Exception {
        List<String> command = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2",
                "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_shape_mutator_recording_probe.c").toString());
        command.addAll(Arrays.asList("-pthread", "-lm", "-o", executable.toString()));
        Process process = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), text);
    }
}
