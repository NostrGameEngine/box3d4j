package org.box3d4j;

import static org.box3d4j.B3.b3ComputeCapsuleAABB;
import static org.box3d4j.B3.b3ComputeCapsuleMass;
import static org.box3d4j.B3.b3ComputeSphereAABB;
import static org.box3d4j.B3.b3ComputeSphereMass;
import static org.box3d4j.B3.b3RayCastCapsule;
import static org.box3d4j.B3.b3RayCastSphere;
import static org.box3d4j.B3.b3Transform_identity;
import static org.box3d4j.B3.b3Vec3_zero;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class SphereCapsuleParityTest {
    @Test
    void geometryAndRayOutputsMatchUpstreamCBitForBit() throws Exception {
        List<String> lines = new ArrayList<>();
        b3Sphere sphere = new b3Sphere(new b3Vec3(1, 0, 0), 1);
        b3Capsule capsule = new b3Capsule(new b3Vec3(-1, 0, 0), new b3Vec3(1, 0, 0), 1);
        b3MassData sm = b3ComputeSphereMass(sphere, 1);
        b3MassData cm = b3ComputeCapsuleMass(capsule, 1);
        lines.add(format("sphereMass %08x %08x %08x %08x", bits(sm.mass), bits(sm.inertia.cx.x),
                bits(sm.inertia.cy.y), bits(sm.inertia.cz.z)));
        lines.add(format("capsuleMass %08x %08x %08x %08x", bits(cm.mass), bits(cm.inertia.cx.x),
                bits(cm.inertia.cy.y), bits(cm.inertia.cz.z)));
        b3AABB sa = b3ComputeSphereAABB(sphere, b3Transform_identity);
        b3AABB ca = b3ComputeCapsuleAABB(capsule, b3Transform_identity);
        addVec(lines, "sphereLower", sa.lowerBound);
        addVec(lines, "sphereUpper", sa.upperBound);
        addVec(lines, "capsuleLower", ca.lowerBound);
        addVec(lines, "capsuleUpper", ca.upperBound);

        b3Sphere unit = new b3Sphere(b3Vec3_zero, 1);
        addCast(lines, "sphereHit", b3RayCastSphere(unit, ray(-4, 0, 0, 8, 0, 0)));
        addCast(lines, "sphereOverlap", b3RayCastSphere(unit, ray(0.3f, 0, 0, 8, 0, 0)));
        b3Capsule rayCapsule = new b3Capsule(new b3Vec3(-2, 0, 0), new b3Vec3(2, 0, 0), 1);
        addCast(lines, "capsuleSide", b3RayCastCapsule(rayCapsule, ray(0, 3, 0, 0, -6, 0)));
        addCast(lines, "capsuleOblique", b3RayCastCapsule(rayCapsule, ray(-3, 3, 0, 4, -4, 0)));
        addCast(lines, "capsuleCap", b3RayCastCapsule(rayCapsule, ray(5, 0, 0, -8, 0, 0)));
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static b3RayCastInput ray(float ox, float oy, float oz, float dx, float dy, float dz) {
        return new b3RayCastInput(new b3Vec3(ox, oy, oz), new b3Vec3(dx, dy, dz), 1.0f);
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String format(String pattern, Object... values) {
        return String.format(Locale.ROOT, pattern, values);
    }

    private static void addVec(List<String> lines, String label, b3Vec3 value) {
        lines.add(format("%s %08x %08x %08x", label, bits(value.x), bits(value.y), bits(value.z)));
    }

    private static void addCast(List<String> lines, String label, b3CastOutput out) {
        lines.add(format("%s %d %08x %08x %08x %08x %08x %08x %08x", label, out.hit ? 1 : 0,
                bits(out.fraction), bits(out.point.x), bits(out.point.y), bits(out.point.z),
                bits(out.normal.x), bits(out.normal.y), bits(out.normal.z)));
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path outputDir = root.resolve("build/parity");
        Files.createDirectories(outputDir);
        Path probe = outputDir.resolve("box3d_sphere_capsule_probe");
        List<String> command = new ArrayList<>();
        command.add("clang");
        command.add("-std=c17");
        command.add("-O2");
        command.add("-ffp-contract=off");
        command.add("-DBOX3D_DISABLE_SIMD");
        command.add("-I" + root.resolve("vendor/box3d/include"));
        command.add("-I" + root.resolve("vendor/box3d/src"));
        try (java.util.stream.Stream<Path> stream = Files.list(root.resolve("vendor/box3d/src"))) {
            stream.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted().map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_sphere_capsule_probe.c").toString());
        command.add("-pthread");
        command.add("-lm");
        command.add("-o");
        command.add(probe.toString());
        Process compile = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String compileOutput = new String(compile.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, compile.waitFor(), compileOutput);
        Process run = new ProcessBuilder(probe.toString()).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String output = new String(run.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, run.waitFor(), output);
        return output;
    }
}
