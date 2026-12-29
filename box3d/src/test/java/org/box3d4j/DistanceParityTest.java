package org.box3d4j;

import static org.box3d4j.B3.B3_PI;
import static org.box3d4j.B3.b3GetSweepTransform;
import static org.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.box3d4j.B3.b3Normalize;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3ShapeCast;
import static org.box3d4j.B3.b3ShapeCastSphere;
import static org.box3d4j.B3.b3ShapeDistance;
import static org.box3d4j.B3.b3TimeOfImpact;
import static org.box3d4j.B3.b3Transform_identity;
import static org.box3d4j.B3.b3Vec3_axisZ;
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

final class DistanceParityTest {
    @Test
    void gjkWitnessesCacheAndIterationsMatchUpstreamCBitForBit() throws Exception {
        assertEquals(runProbe(), distanceTrace(false));
    }

    @Test
    void fullRadiusMatchesRevisedTimeOfImpact() throws Exception {
        Path reference = Path.of("tools/parity/box3d_distance_804557e.txt");
        assertEquals(Files.readString(reference).trim(), distanceTrace(true));
    }

    private static String distanceTrace(boolean useFullTOIRadius) {
        List<String> lines = new ArrayList<>();
        b3Vec3[] a2 = { v(-1, -1, 0), v(1, -1, 0), v(1, 1, 0), v(-1, 1, 0) };
        b3Vec3[] b2 = { v(2, -1, 0), v(2, 1, 0) };
        b3SimplexCache cache = new b3SimplexCache();
        add(lines, "planar",
                b3ShapeDistance(input(a2, 0, b2, 0, b3Transform_identity, false), cache, null, 0), cache);
        b3ShapeCastPairInput cast = new b3ShapeCastPairInput();
        cast.proxyA = new b3ShapeProxy(a2, a2.length, 0);
        cast.proxyB = new b3ShapeProxy(b2, b2.length, 0);
        cast.transform = b3Transform_identity.copy();
        cast.translationB = v(-2, 0, 0);
        cast.maxFraction = 1.0f;
        addCast(lines, "shapeCast", b3ShapeCast(cast));

        b3ShapeCastInput sphereCast = new b3ShapeCastInput();
        sphereCast.proxy = new b3ShapeProxy(new b3Vec3[] { v(4, 0, 0) }, 1, 0.5f);
        sphereCast.translation = v(-5, 0, 0);
        sphereCast.maxFraction = 1.0f;
        addCast(lines, "sphereShapeCast", b3ShapeCastSphere(new b3Sphere(b3Vec3_zero, 1.0f), sphereCast));

        b3Sweep sweep = new b3Sweep();
        sweep.localCenter = v(0.25f, 0, 0);
        sweep.c1 = v(1, 2, 3);
        sweep.c2 = v(5, 2, 3);
        sweep.q2 = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI);
        b3Transform sweepTransform = b3GetSweepTransform(sweep, 0.5f);
        lines.add(format("sweep %08x %08x %08x %08x %08x %08x %08x",
                bits(sweepTransform.p.x), bits(sweepTransform.p.y), bits(sweepTransform.p.z),
                bits(sweepTransform.q.v.x), bits(sweepTransform.q.v.y), bits(sweepTransform.q.v.z),
                bits(sweepTransform.q.s)));

        b3Vec3[] tetra = { v(1, 0, -0.5f), v(-1, 0, -0.5f), v(0, 1, 0.5f), v(0, -1, 0.5f) };
        b3Transform rotated = new b3Transform(v(4, 0.25f, -0.5f),
                b3MakeQuatFromAxisAngle(b3Normalize(v(1, 2, 3)), 0.35f));
        cache = new b3SimplexCache();
        add(lines, "rotated", b3ShapeDistance(input(tetra, 0, tetra, 0, rotated, false), cache, null, 0),
                cache);

        b3DistanceInput radii = input(new b3Vec3[] { v(0, 0, 0) }, 0.5f,
                new b3Vec3[] { v(3, 0, 0) }, 0.75f, b3Transform_identity, true);
        cache = new b3SimplexCache();
        add(lines, "radii", b3ShapeDistance(radii, cache, null, 0), cache);
        add(lines, "radiiWarm", b3ShapeDistance(radii, cache, null, 0), cache);

        b3Transform overlap = new b3Transform(v(0.1f, -0.1f, 0.05f), b3Quat_identity);
        cache = new b3SimplexCache();
        add(lines, "overlap", b3ShapeDistance(input(tetra, 0, tetra, 0, overlap, false), cache, null, 0),
                cache);

        b3TOIInput toi = toiInput(useFullTOIRadius, a2, 0, b2, 0);
        toi.sweepB.c2 = v(-2, 0, 0);
        addTOI(lines, "toiBasic", b3TimeOfImpact(toi));

        b3Vec3[] onePoint = { v(0, 0, 0) };
        b3TOIInput overlapping = toiInput(useFullTOIRadius, onePoint, 1, onePoint, 1);
        addTOI(lines, "toiOverlap", b3TimeOfImpact(overlapping));
        b3TOIInput separated = toiInput(useFullTOIRadius, onePoint, 0.5f, onePoint, 0.5f);
        separated.sweepB.c1 = v(4, 0, 0);
        separated.sweepB.c2 = v(6, 0, 0);
        addTOI(lines, "toiSeparated", b3TimeOfImpact(separated));

        b3TOIInput rotating = toiInput(useFullTOIRadius, tetra, 0.1f, tetra, 0.15f);
        rotating.sweepB.c1 = v(4, 0.3f, -0.2f);
        rotating.sweepB.c2 = v(-1, 0.2f, 0.1f);
        rotating.sweepB.q2 = b3MakeQuatFromAxisAngle(b3Normalize(v(1, 2, 3)), 1.0f);
        addTOI(lines, "toiRotated", b3TimeOfImpact(rotating));
        return String.join("\n", lines);
    }

    private static void add(List<String> lines, String label, b3DistanceOutput out, b3SimplexCache cache) {
        StringBuilder line = new StringBuilder(format(
                "%s %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %d %d %d %08x",
                label, bits(out.distance), bits(out.pointA.x), bits(out.pointA.y), bits(out.pointA.z),
                bits(out.pointB.x), bits(out.pointB.y), bits(out.pointB.z), bits(out.normal.x),
                bits(out.normal.y),
                bits(out.normal.z), out.iterations, out.simplexCount, cache.count, bits(cache.metric)));
        for (int i = 0; i < cache.count; ++i) {
            line.append(' ').append(cache.indexA[i]).append(' ').append(cache.indexB[i]);
        }
        lines.add(line.toString());
    }

    private static void addCast(List<String> lines, String label, b3CastOutput out) {
        lines.add(format("%s %d %08x %08x %08x %08x %08x %08x %08x %d", label, out.hit ? 1 : 0,
                bits(out.fraction), bits(out.point.x), bits(out.point.y), bits(out.point.z),
                bits(out.normal.x), bits(out.normal.y), bits(out.normal.z), out.iterations));
    }

    private static void addTOI(List<String> lines, String label, b3TOIOutput out) {
        lines.add(format("%s %d %08x %08x %08x %08x %08x %08x %08x %08x %d %d %d %d",
                label, out.state, bits(out.fraction), bits(out.distance), bits(out.point.x),
                bits(out.point.y),
                bits(out.point.z), bits(out.normal.x), bits(out.normal.y), bits(out.normal.z),
                out.distanceIterations, out.pushBackIterations, out.rootIterations,
                out.usedFallback ? 1 : 0));
    }

    private static b3TOIInput toiInput(boolean useFullTOIRadius, b3Vec3[] a, float radiusA,
            b3Vec3[] b, float radiusB) {
        b3TOIInput input = new b3TOIInput();
        input.useFullTOIRadius = useFullTOIRadius;
        input.proxyA = new b3ShapeProxy(a, a.length, radiusA);
        input.proxyB = new b3ShapeProxy(b, b.length, radiusB);
        input.maxFraction = 1.0f;
        return input;
    }

    private static b3DistanceInput input(b3Vec3[] a, float ra, b3Vec3[] b, float rb,
            b3Transform transform, boolean useRadii) {
        b3DistanceInput input = new b3DistanceInput();
        input.proxyA = new b3ShapeProxy(a, a.length, ra);
        input.proxyB = new b3ShapeProxy(b, b.length, rb);
        input.transform = transform.copy();
        input.useRadii = useRadii;
        return input;
    }

    private static b3Vec3 v(float x, float y, float z) {
        return new b3Vec3(x, y, z);
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String format(String pattern, Object... values) {
        return String.format(Locale.ROOT, pattern, values);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path outputDir = root.resolve("build/parity");
        Files.createDirectories(outputDir);
        Path probe = outputDir.resolve("box3d_distance_probe");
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
        command.add(root.resolve("tools/parity/box3d_distance_probe.c").toString());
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
