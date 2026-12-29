package org.box3d4j;

import static org.box3d4j.B3.B3_GYROSCOPIC_ITERATIONS;
import static org.box3d4j.B3.B3_MAX_MESH_CONTACT_TRIANGLES;
import static org.box3d4j.B3.B3_PARALLEL_EDGE_TOL;
import static org.box3d4j.B3.B3_PI;
import static org.box3d4j.B3.b3AABB_Area;
import static org.box3d4j.B3.b3AABB_Center;
import static org.box3d4j.B3.b3Atan2;
import static org.box3d4j.B3.b3ComputeCosSin;
import static org.box3d4j.B3.b3ComputeQuatBetweenUnitVectors;
import static org.box3d4j.B3.b3GetVersion;
import static org.box3d4j.B3.b3InvertMatrix;
import static org.box3d4j.B3.b3IsDoublePrecision;
import static org.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.box3d4j.B3.b3MulTransforms;
import static org.box3d4j.B3.b3Normalize;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3RayCastAABB;
import static org.box3d4j.B3.b3SegmentDistance;
import static org.box3d4j.B3.b3TransformPoint;
import static org.box3d4j.B3.b3UnwindAngle;
import static org.box3d4j.B3.b3Vec3_axisX;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class MathParityTest {
    @Test
    void selectedMathOutputsMatchUpstreamCBitForBit() throws Exception {
        List<String> actual = new ArrayList<>();
        b3Version version = b3GetVersion();
        actual.add(String.format(Locale.ROOT, "version %d %d %d %d", version.major, version.minor,
                version.revision,
                b3IsDoublePrecision() ? 1 : 0));

        actual.add(String.format(Locale.ROOT, "constants %d %d %08x", B3_GYROSCOPIC_ITERATIONS,
                B3_MAX_MESH_CONTACT_TRIANGLES, bits(B3_PARALLEL_EDGE_TOL)));

        float[][] atanInputs = {
                { 1.0f, 0.0f }, { -1.0f, 0.0f }, { 0.0f, 1.0f }, { 0.0f, -1.0f },
                { 0.0f, 0.0f }, { 0.75f, -0.25f }, { -0.33f, 0.91f },
        };
        for (int i = 0; i < atanInputs.length; ++i) {
            actual.add(String.format(Locale.ROOT, "atan %d %08x", i,
                    bits(b3Atan2(atanInputs[i][0], atanInputs[i][1]))));
        }

        float[] angles = { -10.0f * B3_PI, -3.25f, -1.0f, 0.0f, 0.5f * B3_PI, 2.75f, 10.0f * B3_PI };
        for (int i = 0; i < angles.length; ++i) {
            b3CosSin cs = b3ComputeCosSin(angles[i]);
            actual.add(String.format(Locale.ROOT, "cs %d %08x %08x %08x", i, bits(cs.cosine), bits(cs.sine),
                    bits(b3UnwindAngle(angles[i]))));
        }

        b3Vec3 axis = b3Normalize(new b3Vec3(-0.75f, 0.5f, 1.0f));
        b3Transform a = new b3Transform(new b3Vec3(-2.0f, 3.0f, 0.0f), b3Quat_identity);
        b3Transform b = new b3Transform(new b3Vec3(1.0f, 0.0f, 0.0f), b3MakeQuatFromAxisAngle(axis, B3_PI));
        b3Vec3 point = new b3Vec3(2.0f, 2.0f, 2.0f);
        addVec(actual, "transformNested", b3TransformPoint(b, b3TransformPoint(a, point)));
        addVec(actual, "transformMul", b3TransformPoint(b3MulTransforms(b, a), point));

        b3Quat between = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisX, new b3Vec3(0.0f, -1.0f, 0.0f));
        actual.add(String.format(Locale.ROOT, "between %08x %08x %08x %08x", bits(between.v.x),
                bits(between.v.y),
                bits(between.v.z), bits(between.s)));

        b3Matrix3 matrix = new b3Matrix3(new b3Vec3(3.0f, 1.0f, -1.0f),
                new b3Vec3(-1.0f, 3.0f, 1.0f), new b3Vec3(1.0f, -1.0f, 3.0f));
        b3Matrix3 inverse = b3InvertMatrix(matrix);
        addVec(actual, "inverseX", inverse.cx);
        addVec(actual, "inverseY", inverse.cy);
        addVec(actual, "inverseZ", inverse.cz);

        b3AABB box = new b3AABB(new b3Vec3(-2.0f, -1.0f, -3.0f), new b3Vec3(4.0f, 5.0f, 7.0f));
        addVec(actual, "aabbCenter", b3AABB_Center(box));
        actual.add(String.format(Locale.ROOT, "aabbArea %08x", bits(b3AABB_Area(box))));

        b3SegmentDistanceResult segment = b3SegmentDistance(
                new b3Vec3(-1.0f, 0.0f, 0.0f), new b3Vec3(1.0f, 0.0f, 0.0f),
                new b3Vec3(0.0f, -1.0f, 0.0f), new b3Vec3(0.0f, 1.0f, 0.0f));
        actual.add(String.format(Locale.ROOT, "segment %08x %08x", bits(segment.fraction1),
                bits(segment.fraction2)));
        addVec(actual, "segmentP1", segment.point1);
        addVec(actual, "segmentP2", segment.point2);

        b3AABB rayBox = new b3AABB(new b3Vec3(-2, -1, -3), new b3Vec3(2, 1, 3));
        b3Vec3[] rayStarts = { new b3Vec3(-5, 0, 0), new b3Vec3(0, 0, 0),
                new b3Vec3(-5, 2, 0), new b3Vec3(0, 0, 0), new b3Vec3(5, 0, 0) };
        b3Vec3[] rayEnds = { new b3Vec3(5, 0, 0), new b3Vec3(5, 0, 0),
                new b3Vec3(5, 2, 0), new b3Vec3(0, 0, 0), new b3Vec3(5, 0, 0) };
        for (int i = 0; i < rayStarts.length; ++i) {
            float[] minFraction = { -1 };
            float[] maxFraction = { -1 };
            boolean hit = b3RayCastAABB(rayBox, rayStarts[i], rayEnds[i], minFraction, maxFraction);
            actual.add(String.format(Locale.ROOT, "aabbRay %d %d %08x %08x", i, hit ? 1 : 0,
                    bits(minFraction[0]), bits(maxFraction[0])));
        }

        assertEquals(runProbe(), String.join("\n", actual));
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static void addVec(List<String> lines, String label, b3Vec3 value) {
        lines.add(String.format(Locale.ROOT, "%s %08x %08x %08x", label, bits(value.x), bits(value.y),
                bits(value.z)));
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path outputDir = root.resolve("build/parity");
        Files.createDirectories(outputDir);
        Path probe = outputDir.resolve("box3d_math_probe");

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
                    .sorted()
                    .map(Path::toString)
                    .forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_math_probe.c").toString());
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
