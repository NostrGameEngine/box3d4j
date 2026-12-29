package org.box3d4j;

import static org.box3d4j.B3.b3CollideCapsuleAndSphere;
import static org.box3d4j.B3.b3CollideCapsules;
import static org.box3d4j.B3.b3CollideHullAndCapsule;
import static org.box3d4j.B3.b3CollideHullAndSphere;
import static org.box3d4j.B3.b3CollideHulls;
import static org.box3d4j.B3.b3CollideSpheres;
import static org.box3d4j.B3.b3CollideTriangleAndCapsule;
import static org.box3d4j.B3.b3CollideTriangleAndHull;
import static org.box3d4j.B3.b3CollideTriangleAndSphere;
import static org.box3d4j.B3.b3MakeBoxHull;
import static org.box3d4j.B3.b3MakeCubeHull;
import static org.box3d4j.B3.b3MakeFeatureId;
import static org.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3Transform_identity;
import static org.box3d4j.B3.b3Vec3_axisY;
import static org.box3d4j.B3.b3_allFlatEdges;
import static org.box3d4j.B3.b3_manualEdgePairAxis;
import static org.box3d4j.B3.b3_manualFaceAxisA;
import static org.box3d4j.B3.b3_manualFaceAxisB;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class ManifoldParityTest {
    @Test
    void primitiveAndHullSphereManifoldsMatchUpstreamBitForBit() throws Exception {
        List<String> lines = new ArrayList<>();
        b3Sphere sphereA = new b3Sphere(new b3Vec3(), 1);
        b3Sphere sphereB = new b3Sphere(new b3Vec3(1.5f, 0.25f, 0), 0.75f);
        b3LocalManifold manifold = new b3LocalManifold(8);
        b3CollideSpheres(manifold, 8, sphereA, sphereB, b3Transform_identity);
        addManifold(lines, "sphere", manifold);

        sphereB.center = new b3Vec3();
        manifold = new b3LocalManifold(8);
        b3CollideSpheres(manifold, 8, sphereA, sphereB, b3Transform_identity);
        addManifold(lines, "sphereCoincident", manifold);
        sphereB.center = new b3Vec3(4, 0, 0);
        manifold = new b3LocalManifold(8);
        b3CollideSpheres(manifold, 8, sphereA, sphereB, b3Transform_identity);
        addManifold(lines, "sphereMiss", manifold);

        b3Capsule capsuleA = new b3Capsule(new b3Vec3(-1, 0, 0), new b3Vec3(1, 0, 0), 0.5f);
        sphereB = new b3Sphere(new b3Vec3(0, 0.75f, 0), 0.5f);
        manifold = new b3LocalManifold(8);
        b3CollideCapsuleAndSphere(manifold, 8, capsuleA, sphereB, b3Transform_identity);
        addManifold(lines, "capsuleSphere", manifold);

        b3HullData box = b3MakeCubeHull(1).base;
        sphereB = new b3Sphere(new b3Vec3(1.4f, 0.2f, -0.1f), 0.5f);
        b3SimplexCache cache = new b3SimplexCache();
        manifold = new b3LocalManifold(8);
        b3CollideHullAndSphere(manifold, 8, box, sphereB, b3Transform_identity, cache);
        addManifold(lines, "hullSphereShallow", manifold);
        lines.add(format("cache %08x %d %d %d", bits(cache.metric), cache.count, cache.indexA[0],
                cache.indexB[0]));

        sphereB.center = new b3Vec3(0.8f, 0.2f, -0.1f);
        cache = new b3SimplexCache();
        manifold = new b3LocalManifold(8);
        b3CollideHullAndSphere(manifold, 8, box, sphereB, b3Transform_identity, cache);
        addManifold(lines, "hullSphereDeep", manifold);

        sphereB.center = new b3Vec3(2, 0, 0);
        cache = new b3SimplexCache();
        manifold = new b3LocalManifold(8);
        b3CollideHullAndSphere(manifold, 8, box, sphereB, b3Transform_identity, cache);
        addManifold(lines, "hullSphereMiss", manifold);
        lines.add(format("missCache %08x %d", bits(cache.metric), cache.count));

        b3Capsule capsuleB = new b3Capsule(new b3Vec3(-1, 0.8f, 0), new b3Vec3(1, 0.8f, 0), 0.5f);
        manifold = new b3LocalManifold(8);
        b3CollideCapsules(manifold, 8, capsuleA, capsuleB, b3Transform_identity);
        addManifold(lines, "capsulesParallel", manifold);
        capsuleB.center1 = new b3Vec3(0, 0.8f, -1);
        capsuleB.center2 = new b3Vec3(0, 0.8f, 1);
        manifold = new b3LocalManifold(8);
        b3CollideCapsules(manifold, 8, capsuleA, capsuleB, b3Transform_identity);
        addManifold(lines, "capsulesSkew", manifold);
        capsuleB.center1.y = 3;
        capsuleB.center2.y = 3;
        manifold = new b3LocalManifold(8);
        b3CollideCapsules(manifold, 8, capsuleA, capsuleB, b3Transform_identity);
        addManifold(lines, "capsulesMiss", manifold);

        b3Capsule faceCapsule = new b3Capsule(new b3Vec3(1.4f, -0.5f, 0), new b3Vec3(1.4f, 0.5f, 0), 0.5f);
        b3SimplexCache capsuleCache = new b3SimplexCache();
        manifold = new b3LocalManifold(8);
        b3CollideHullAndCapsule(manifold, 8, box, faceCapsule, b3Transform_identity, capsuleCache);
        addManifold(lines, "hullCapsuleShallow", manifold);
        lines.add(format("capsuleCache %08x %d %d %d", bits(capsuleCache.metric), capsuleCache.count,
                capsuleCache.indexA[0], capsuleCache.indexB[0]));
        faceCapsule.center1.x = 0.8f;
        faceCapsule.center2.x = 0.8f;
        capsuleCache = new b3SimplexCache();
        manifold = new b3LocalManifold(8);
        b3CollideHullAndCapsule(manifold, 8, box, faceCapsule, b3Transform_identity, capsuleCache);
        addManifold(lines, "hullCapsuleDeep", manifold);
        faceCapsule.center1.x = 3;
        faceCapsule.center2.x = 3;
        capsuleCache = new b3SimplexCache();
        manifold = new b3LocalManifold(8);
        b3CollideHullAndCapsule(manifold, 8, box, faceCapsule, b3Transform_identity, capsuleCache);
        addManifold(lines, "hullCapsuleMiss", manifold);

        b3HullData boxB = b3MakeBoxHull(0.75f, 0.8f, 0.6f).base;
        b3Transform faceTransform = new b3Transform(new b3Vec3(1.5f, 0, 0), b3Quat_identity);
        b3SATCache sat = new b3SATCache();
        manifold = new b3LocalManifold(8);
        b3CollideHulls(manifold, 8, box, boxB, faceTransform, sat);
        addManifold(lines, "hullsFace", manifold);
        addSat(lines, "sat", sat);
        manifold = new b3LocalManifold(8);
        b3CollideHulls(manifold, 8, box, boxB, faceTransform, sat);
        addManifold(lines, "hullsFaceCached", manifold);
        addSat(lines, "satCached", sat);

        b3Transform edgeTransform = new b3Transform(new b3Vec3(1.45f, 0, 1.25f),
                b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.6f));
        sat = new b3SATCache();
        manifold = new b3LocalManifold(8);
        b3CollideHulls(manifold, 8, box, boxB, edgeTransform, sat);
        addManifold(lines, "hullsRotated", manifold);
        addSat(lines, "satRotated", sat);
        b3Transform missTransform = new b3Transform(new b3Vec3(4, 0, 0), b3Quat_identity);
        sat = new b3SATCache();
        manifold = new b3LocalManifold(8);
        b3CollideHulls(manifold, 8, box, boxB, missTransform, sat);
        addManifold(lines, "hullsMiss", manifold);
        addSat(lines, "satMiss", sat);

        sat = new b3SATCache();
        sat.type = b3_manualFaceAxisA;
        manifold = new b3LocalManifold(8);
        b3CollideHulls(manifold, 8, box, boxB, faceTransform, sat);
        addManifold(lines, "hullsManualA", manifold);
        sat = new b3SATCache();
        sat.type = b3_manualFaceAxisB;
        manifold = new b3LocalManifold(8);
        b3CollideHulls(manifold, 8, box, boxB, faceTransform, sat);
        addManifold(lines, "hullsManualB", manifold);
        sat = new b3SATCache();
        sat.type = b3_manualEdgePairAxis;
        manifold = new b3LocalManifold(8);
        b3CollideHulls(manifold, 8, box, boxB, edgeTransform, sat);
        addManifold(lines, "hullsManualEdge", manifold);

        b3Vec3[] triangle = { new b3Vec3(-2, 0, -2), new b3Vec3(0, 0, 2), new b3Vec3(2, 0, -2) };
        b3Sphere triangleSphere = new b3Sphere(new b3Vec3(0, 0.4f, 0), 0.5f);
        manifold = new b3LocalManifold(8);
        b3CollideTriangleAndSphere(manifold, 8, triangle, triangleSphere);
        addManifold(lines, "sphereTriangleFace", manifold);
        addTriangleMeta(lines, manifold);
        triangleSphere.center = new b3Vec3(2.1f, 0.2f, -1.9f);
        manifold = new b3LocalManifold(8);
        b3CollideTriangleAndSphere(manifold, 8, triangle, triangleSphere);
        addManifold(lines, "sphereTriangleEdge", manifold);
        addTriangleMeta(lines, manifold);
        triangleSphere.center = new b3Vec3(0, -0.2f, 0);
        manifold = new b3LocalManifold(8);
        b3CollideTriangleAndSphere(manifold, 8, triangle, triangleSphere);
        addManifold(lines, "sphereTriangleBack", manifold);

        b3Capsule triangleCapsule = new b3Capsule(new b3Vec3(-0.5f, 0.4f, 0), new b3Vec3(0.5f, 0.4f, 0),
                0.5f);
        b3SimplexCache triangleCache = new b3SimplexCache();
        manifold = new b3LocalManifold(8);
        b3CollideTriangleAndCapsule(manifold, 8, triangle, triangleCapsule, triangleCache);
        addManifold(lines, "capsuleTriangleFace", manifold);
        addTriangleCapsuleMeta(lines, manifold, triangleCache);
        triangleCapsule.center1 = new b3Vec3(2.1f, 0.2f, -1);
        triangleCapsule.center2 = new b3Vec3(2.1f, 0.2f, 1);
        triangleCache = new b3SimplexCache();
        manifold = new b3LocalManifold(8);
        b3CollideTriangleAndCapsule(manifold, 8, triangle, triangleCapsule, triangleCache);
        addManifold(lines, "capsuleTriangleEdge", manifold);
        addTriangleCapsuleMeta(lines, manifold, triangleCache);
        triangleCapsule.center1 = new b3Vec3(-0.5f, 2, 0);
        triangleCapsule.center2 = new b3Vec3(0.5f, 2, 0);
        triangleCache = new b3SimplexCache();
        manifold = new b3LocalManifold(8);
        b3CollideTriangleAndCapsule(manifold, 8, triangle, triangleCapsule, triangleCache);
        addManifold(lines, "capsuleTriangleMiss", manifold);

        b3Vec3 hv1 = new b3Vec3(-3, -0.8f, -3);
        b3Vec3 hv2 = new b3Vec3(0, -0.8f, 3);
        b3Vec3 hv3 = new b3Vec3(3, -0.8f, -3);
        sat = new b3SATCache();
        manifold = new b3LocalManifold(8);
        b3CollideTriangleAndHull(manifold, 8, hv1, hv2, hv3, 0, box, sat, true);
        addManifold(lines, "hullTriangleFace", manifold);
        addHullTriangleMeta(lines, manifold, sat);
        manifold = new b3LocalManifold(8);
        b3CollideTriangleAndHull(manifold, 8, hv1, hv2, hv3, 0, box, sat, true);
        addManifold(lines, "hullTriangleCached", manifold);
        addHullTriangleMeta(lines, manifold, sat);

        b3Vec3 sv1 = new b3Vec3(-3, -1.02f, -3);
        b3Vec3 sv2 = new b3Vec3(0, -1.02f, 3);
        b3Vec3 sv3 = new b3Vec3(3, -1.02f, -3);
        sat = new b3SATCache();
        manifold = new b3LocalManifold(8);
        b3CollideTriangleAndHull(manifold, 8, sv1, sv2, sv3, 0, box, sat, true);
        addManifold(lines, "hullTriangleSpeculative", manifold);
        addHullTriangleMeta(lines, manifold, sat);
        sat = new b3SATCache();
        manifold = new b3LocalManifold(8);
        b3CollideTriangleAndHull(manifold, 8, sv1, sv2, sv3, 0, box, sat, false);
        addManifold(lines, "hullTriangleSpeculativeDisabled", manifold);
        addHullTriangleMeta(lines, manifold, sat);

        sat = new b3SATCache();
        sat.type = b3_manualFaceAxisA;
        manifold = new b3LocalManifold(8);
        b3CollideTriangleAndHull(manifold, 8, hv1, hv2, hv3, b3_allFlatEdges, box, sat, true);
        addManifold(lines, "hullTriangleManualA", manifold);
        addHullTriangleMeta(lines, manifold, sat);
        sat = new b3SATCache();
        sat.type = b3_manualFaceAxisB;
        manifold = new b3LocalManifold(8);
        b3CollideTriangleAndHull(manifold, 8, hv1, hv2, hv3, b3_allFlatEdges, box, sat, true);
        addManifold(lines, "hullTriangleManualB", manifold);
        addHullTriangleMeta(lines, manifold, sat);
        sat = new b3SATCache();
        sat.type = b3_manualEdgePairAxis;
        manifold = new b3LocalManifold(8);
        b3CollideTriangleAndHull(manifold, 8, hv1, hv2, hv3, b3_allFlatEdges, box, sat, true);
        addManifold(lines, "hullTriangleManualEdge", manifold);
        addHullTriangleMeta(lines, manifold, sat);

        sat = new b3SATCache();
        manifold = new b3LocalManifold(8);
        b3CollideTriangleAndHull(manifold, 8, new b3Vec3(-3, -1.2f, -3), new b3Vec3(0, -1.2f, 3),
                new b3Vec3(3, -1.2f, -3), 0, box, sat, true);
        addManifold(lines, "hullTriangleMiss", manifold);
        addHullTriangleMeta(lines, manifold, sat);
        sat = new b3SATCache();
        manifold = new b3LocalManifold(8);
        b3CollideTriangleAndHull(manifold, 8, new b3Vec3(-3, 0.8f, -3), new b3Vec3(0, 0.8f, 3),
                new b3Vec3(3, 0.8f, -3), 0, box, sat, true);
        addManifold(lines, "hullTriangleBack", manifold);
        addHullTriangleMeta(lines, manifold, sat);
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static void addManifold(List<String> lines, String label, b3LocalManifold manifold) {
        lines.add(format("%s %d %08x %08x %08x", label, manifold.pointCount,
                bits(manifold.normal.x), bits(manifold.normal.y), bits(manifold.normal.z)));
        for (int i = 0; i < manifold.pointCount; ++i) {
            b3LocalManifoldPoint p = manifold.points[i];
            lines.add(format("p %d %08x %08x %08x %08x %d %d %d %d %08x", i,
                    bits(p.point.x), bits(p.point.y), bits(p.point.z), bits(p.separation),
                    p.pair.owner1, p.pair.index1, p.pair.owner2, p.pair.index2, b3MakeFeatureId(p.pair)));
        }
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static void addSat(List<String> lines, String label, b3SATCache cache) {
        lines.add(format("%s %08x %d %d %d %d", label, bits(cache.separation), cache.type,
                cache.indexA, cache.indexB, cache.hit));
    }

    private static void addTriangleMeta(List<String> lines, b3LocalManifold manifold) {
        lines.add(format("triMeta %d %08x", manifold.feature, bits(manifold.squaredDistance)));
    }

    private static void addTriangleCapsuleMeta(List<String> lines, b3LocalManifold manifold,
            b3SimplexCache cache) {
        lines.add(format("triCapsuleMeta %d %08x %d %d %d", manifold.feature, bits(cache.metric),
                cache.count, cache.indexA[0], cache.indexB[0]));
    }

    private static void addHullTriangleMeta(List<String> lines, b3LocalManifold manifold, b3SATCache cache) {
        lines.add(format("hullTriMeta %d %08x %d %d %d %d", manifold.feature, bits(cache.separation),
                cache.type, cache.indexA, cache.indexB, cache.hit));
    }

    private static String format(String pattern, Object... values) {
        return String.format(Locale.ROOT, pattern, values);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path outputDir = root.resolve("build/parity");
        Files.createDirectories(outputDir);
        Path probe = outputDir.resolve("box3d_manifold_probe");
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
        command.add(root.resolve("tools/parity/box3d_manifold_probe.c").toString());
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
