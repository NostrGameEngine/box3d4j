package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3InvMulWorldTransforms;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3Pos_zero;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3ShapeCast;
import static org.ngengine.box3d4j.B3.b3ShapeDistance;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3TimeOfImpact;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3WorldTransform_identity;
import static org.ngengine.box3d4j.B3.b3World_CastShape;
import static org.ngengine.box3d4j.B3.b3World_GetBounds;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import org.ngengine.box3d4j.samples.CastWorld;
import org.ngengine.box3d4j.samples.InitialOverlap;
import org.ngengine.box3d4j.samples.LongRayCast;
import org.ngengine.box3d4j.samples.MeshScale;
import org.ngengine.box3d4j.samples.OverlapWorld;
import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.ShapeCast;
import org.junit.jupiter.api.Test;

/**
 * Native world-setup and low-level query oracle for Collision samples.
 */
final class CollisionSampleSetupParityTest {
    @Test
    void collisionFixturesMatchThePinnedNativeSample() throws Exception {
        List<String> lines = new ArrayList<>();
        try (SampleScene scene = CastWorld.createScene()) {
            scene.controls().get(4).activate();
            addWorld(lines, "collision-cast-world-spheres", scene);
        }
        try (SampleScene scene = MeshScale.createScene()) {
            addWorld(lines, "collision-mesh-scale", scene);
            addMeshScaleCast(lines, scene.worldId());
        }
        try (SampleScene scene = ShapeCast.createScene()) {
            addWorld(lines, "collision-shape-cast", scene);
        }
        try (SampleScene scene = OverlapWorld.createScene()) {
            addWorld(lines, "collision-overlap-world", scene);
        }
        try (SampleScene scene = LongRayCast.createScene()) {
            addWorld(lines, "collision-long-ray-cast", scene);
        }
        try (SampleScene scene = InitialOverlap.createScene()) {
            addWorld(lines, "collision-initial-overlap", scene);
            addInitialOverlapCast(lines, scene.worldId());
        }
        addShapeCastDebug(lines);
        addDistanceDebug(lines);
        addShapeDistance(lines);
        addTimeOfImpact(lines);
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static void addMeshScaleCast(List<String> lines, b3WorldId world) {
        QueryHit hit = castShape(world, new b3Pos(-2.0f, 0.0f, 0.0f),
                new b3ShapeProxy(new b3Vec3[] { b3Vec3_zero }, 1, 0.25f),
                new b3Vec3(4.0f, 0.0f, 0.0f), false);
        lines.add(String.format(Locale.ROOT,
                "cast mesh-scale %d %08x %08x %08x %08x %08x %08x %08x",
                hit.count, bits(hit.fraction), bits(hit.point.x), bits(hit.point.y),
                bits(hit.point.z), bits(hit.normal.x), bits(hit.normal.y), bits(hit.normal.z)));
    }

    private static void addInitialOverlapCast(List<String> lines, b3WorldId world) {
        b3Capsule capsule = new b3Capsule(new b3Vec3(-2.1f, -0.8f, 0.95f),
                new b3Vec3(-2.1f, 0.2f, 0.95f), 0.25f);
        QueryHit hit = castShape(world, b3Pos_zero,
                new b3ShapeProxy(new b3Vec3[] { capsule.center1, capsule.center2 },
                        2, capsule.radius),
                b3Vec3_zero, true);
        lines.add(String.format(Locale.ROOT,
                "cast initial-overlap %d %08x %08x %08x %08x %08x %08x %08x",
                hit.count, bits(hit.fraction), bits(hit.point.x), bits(hit.point.y),
                bits(hit.point.z), bits(hit.normal.x), bits(hit.normal.y), bits(hit.normal.z)));
    }

    private static QueryHit castShape(b3WorldId world, b3Pos origin, b3ShapeProxy proxy,
            b3Vec3 translation, boolean initialOverlap) {
        QueryHit hit = new QueryHit();
        b3World_CastShape(world, origin, proxy, translation, b3DefaultQueryFilter(),
                (b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, long materialId,
                        int triangleIndex, int childIndex, Object context) -> {
                    if (!initialOverlap && fraction == 0.0f) {
                        return -1.0f;
                    }
                    hit.count = 1;
                    hit.point = new b3Pos(point);
                    hit.normal = normal.copy();
                    hit.fraction = fraction;
                    return fraction;
                }, null);
        return hit;
    }

    private static void addShapeCastDebug(List<String> lines) {
        float scale = 0.01f;
        b3Vec3[] triangle = { scaled(scale, 0.0f, 0.0f, 0.0f),
                scaled(scale, 0.0f, -6400.0f, 0.0f),
                scaled(scale, 6400.0f, 0.0f, 22.609375f) };
        b3Vec3 origin = triangle[0].copy();
        for (int i = 0; i < triangle.length; ++i) {
            triangle[i] = b3Sub(triangle[i], origin);
        }
        b3Capsule capsule = new b3Capsule(
                scaled(scale, 43616.2109375f, -100213.0f, 132631.8125f),
                scaled(scale, 342231.96875f, 359711.6875f, 132631.8125f), scale);
        b3ShapeCastPairInput input = new b3ShapeCastPairInput();
        input.proxyA = new b3ShapeProxy(triangle, 3, 0.0f);
        input.proxyB = new b3ShapeProxy(new b3Vec3[] { capsule.center1, capsule.center2 },
                2, capsule.radius);
        input.transform = new b3Transform(
                b3Sub(scaled(scale, -115200.0f, -19200.0f, -202755.0f), origin),
                b3Quat_identity);
        input.translationB = scaled(scale, 0.008614914f, 0.0f, 72267.1171875f);
        input.maxFraction = 0.970617533f;
        input.canEncroach = false;
        b3CastOutput output = b3ShapeCast(input);
        lines.add(String.format(Locale.ROOT,
                "shape-cast-debug %d %08x %08x %08x %08x %08x %08x %08x %d",
                output.hit ? 1 : 0, bits(output.fraction), bits(output.point.x),
                bits(output.point.y), bits(output.point.z), bits(output.normal.x),
                bits(output.normal.y), bits(output.normal.z), output.iterations));
    }

    private static void addDistanceDebug(List<String> lines) {
        b3BoxHull boxA = b3MakeBoxHull(40.0f, 1.0f, 40.0f);
        b3BoxHull boxB = b3MakeTransformedBoxHull(0.5f, 10.0f, 0.5f,
                new b3Transform(new b3Vec3(0.0f, 10.0f, 0.0f), b3Quat_identity));
        b3WorldTransform transformA = b3WorldTransform_identity.copy();
        b3WorldTransform transformB = new b3WorldTransform(
                new b3Pos(-1.64657831e-6f, 1.00989532471f, 0.0f),
                new b3Quat(0.0f, 0.0f, 0.004947796f, 0.999987781f));
        b3DistanceInput input = new b3DistanceInput();
        input.proxyA = new b3ShapeProxy(boxA.boxPoints, 8, 0.0f);
        input.proxyB = new b3ShapeProxy(boxB.boxPoints, 8, 0.0f);
        input.transform = b3InvMulWorldTransforms(transformA, transformB);
        input.useRadii = false;
        b3DistanceOutput output = b3ShapeDistance(input, new b3SimplexCache(),
                new b3Simplex[32], 32);
        lines.add(String.format(Locale.ROOT,
                "distance-debug %08x %08x %08x %08x %08x %08x %08x %08x %d %d",
                bits(output.distance), bits(output.pointA.x), bits(output.pointA.y),
                bits(output.pointA.z), bits(output.pointB.x), bits(output.pointB.y),
                bits(output.pointB.z), bits(output.normal.y), output.iterations,
                output.simplexCount));
    }

    private static void addShapeDistance(List<String> lines) {
        b3Vec3[] triangle = { new b3Vec3(-1.5f, 0.0f, 0.0f),
                new b3Vec3(1.5f, 0.0f, 0.0f), new b3Vec3(0.0f, 0.0f, 2.0f) };
        b3BoxHull box = b3MakeBoxHull(0.125f, 0.25f, 0.5f);
        b3DistanceInput input = new b3DistanceInput();
        input.proxyA = new b3ShapeProxy(triangle, 3, 0.0f);
        input.proxyB = new b3ShapeProxy(box.boxPoints, 8, 0.0f);
        input.transform = new b3Transform(new b3Vec3(0.0f, 1.0f, 0.0f),
                b3Quat_identity);
        input.useRadii = false;
        b3SimplexCache cache = new b3SimplexCache();
        b3DistanceOutput output = b3ShapeDistance(input, cache, new b3Simplex[20], 20);
        lines.add(String.format(Locale.ROOT,
                "shape-distance %08x %08x %08x %08x %08x %08x %08x %08x %d %d %d",
                bits(output.distance), bits(output.pointA.x), bits(output.pointA.y),
                bits(output.pointA.z), bits(output.pointB.x), bits(output.pointB.y),
                bits(output.pointB.z), bits(output.normal.y), output.iterations,
                output.simplexCount, cache.count));
    }

    private static void addTimeOfImpact(List<String> lines) {
        b3Vec3[] triangle = { new b3Vec3(-4.0f, 0.0f, -4.0f),
                new b3Vec3(-4.0f, 0.0f, -8.0f), new b3Vec3(-8.0f, 0.0f, -8.0f) };
        b3Capsule capsule = new b3Capsule(new b3Vec3(0.0f, -0.2f, 0.0f),
                new b3Vec3(0.0f, 0.2f, 0.0f), 0.02f);
        b3TOIInput input = new b3TOIInput();
        input.proxyA = new b3ShapeProxy(triangle, 3, 0.0f);
        input.proxyB = new b3ShapeProxy(new b3Vec3[] { capsule.center1, capsule.center2 },
                2, capsule.radius);
        input.sweepA.q1.s = 1.0f;
        input.sweepA.q2.s = 1.0f;
        input.sweepB.c1 = new b3Vec3(-4.06512070f, 0.101333618f, -7.87591267f);
        input.sweepB.c2 = new b3Vec3(-4.15895557f, 0.0356027633f, -7.69682646f);
        input.sweepB.q1 = new b3Quat(-0.860495985f, -0.272824734f, 0.0724888667f,
                0.424097389f);
        input.sweepB.q2 = new b3Quat(-0.604184389f, -0.424355596f, 0.0457959622f,
                0.672894001f);
        input.maxFraction = 1.0f;
        b3TOIOutput output = b3TimeOfImpact(input);
        lines.add(String.format(Locale.ROOT,
                "time-of-impact %d %08x %08x %08x %08x %08x %08x %08x %d %d %d",
                output.state, bits(output.fraction), bits(output.point.x), bits(output.point.y),
                bits(output.point.z), bits(output.normal.x), bits(output.normal.y),
                bits(output.normal.z), output.distanceIterations, output.pushBackIterations,
                output.rootIterations));
    }

    private static void addWorld(List<String> lines, String name, SampleScene scene) {
        b3Counters counters = b3World_GetCounters(scene.worldId());
        b3AABB bounds = b3World_GetBounds(scene.worldId());
        lines.add(String.format(Locale.ROOT,
                "world %s %016x %d %d %d %d %08x %08x %08x %08x %08x %08x",
                name, B3WorldPort.getWorldStateHashForTest(scene.worldId()),
                counters.bodyCount, counters.shapeCount, counters.contactCount, counters.jointCount,
                bits(bounds.lowerBound.x), bits(bounds.lowerBound.y), bits(bounds.lowerBound.z),
                bits(bounds.upperBound.x), bits(bounds.upperBound.y), bits(bounds.upperBound.z)));
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static b3Vec3 scaled(float scale, float x, float y, float z) {
        return new b3Vec3(scale * x, scale * y, scale * z);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_collision_sample_probe");
        Files.createDirectories(output);
        List<String> command = new ArrayList<>();
        command.add("clang++");
        command.add("-O2");
        command.add("-ffp-contract=off");
        command.add("-DBOX3D_DISABLE_SIMD");
        command.add("-I" + root.resolve("vendor/box3d/include"));
        command.add("-I" + root.resolve("vendor/box3d/src"));
        command.add("-I" + root.resolve("vendor/box3d/shared"));
        command.add("-I" + root.resolve("vendor/box3d/samples"));
        command.add("-x");
        command.add("c");
        try (java.util.stream.Stream<Path> sources = Files.list(root.resolve("vendor/box3d/src"))) {
            sources.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted(Comparator.naturalOrder()).map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("vendor/box3d/shared/utils.c").toString());
        command.add("-x");
        command.add("c++");
        command.add(root.resolve("tools/parity/box3d_collision_sample_probe.cpp").toString());
        command.add("-pthread");
        command.add("-lm");
        command.add("-o");
        command.add(executable.toString());
        Process compile = new ProcessBuilder(command).directory(root.toFile())
                .redirectErrorStream(true).start();
        String text = new String(compile.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, compile.waitFor(), text);
        Process run = new ProcessBuilder(executable.toString()).directory(root.toFile())
                .redirectErrorStream(true).start();
        text = new String(run.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, run.waitFor(), text);
        return text;
    }

    private static final class QueryHit {
        b3Pos point = new b3Pos();
        b3Vec3 normal = new b3Vec3();
        float fraction;
        int count;
    }
}
