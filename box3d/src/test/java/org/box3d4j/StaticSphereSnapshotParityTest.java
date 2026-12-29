package org.box3d4j;

import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;

final class StaticSphereSnapshotParityTest {
    @Test
    void staticSphereSnapshotMatchesNativeByteForByte() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("static-sphere.snapshot");
        Path exe = out.resolve("box3d_static_sphere_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), nativeFile.toString()).directory(root.toFile())
                .redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(2, 3, -4);
            bodyDef.name = "sphere-body";
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 750;
            shapeDef.explosionScale = .8f;
            shapeDef.baseMaterial.friction = .35f;
            shapeDef.baseMaterial.restitution = .6f;
            shapeDef.baseMaterial.rollingResistance = .12f;
            shapeDef.baseMaterial.tangentVelocity = new b3Vec3(1, 2, 3);
            shapeDef.baseMaterial.userMaterialId = 0x123456789abcdef0L;
            shapeDef.baseMaterial.customColor = 0x7f112233;
            shapeDef.filter.categoryBits = 0x12;
            shapeDef.filter.maskBits = 0x345;
            shapeDef.filter.groupIndex = -7;
            shapeDef.enableCustomFiltering = true;
            shapeDef.enableContactEvents = true;
            shapeDef.enableHitEvents = true;
            shapeDef.enablePreSolveEvents = true;
            b3CreateSphereShape(body, shapeDef, new b3Sphere(new b3Vec3(.25f, -.5f, .75f), 1.25f));
            byte[] javaBytes = B3WorldPort.getBodyOnlySnapshotForTest(world);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static void compile(Path root, Path exe) throws Exception {
        List<String> cmd = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off",
                "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(cmd::add);
        }
        cmd.add(root.resolve("tools/parity/box3d_static_sphere_snapshot_probe.c").toString());
        cmd.addAll(Arrays.asList("-pthread", "-lm", "-o", exe.toString()));
        Process p = new ProcessBuilder(cmd).directory(root.toFile()).redirectErrorStream(true).start();
        String text = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, p.waitFor(), text);
    }
}
