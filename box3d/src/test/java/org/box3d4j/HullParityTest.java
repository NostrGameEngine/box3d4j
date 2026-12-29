package org.box3d4j;

import static org.box3d4j.B3.b3CloneAndTransformHull;
import static org.box3d4j.B3.b3CloneHull;
import static org.box3d4j.B3.b3CollideMoverAndHull;
import static org.box3d4j.B3.b3CompareHullData;
import static org.box3d4j.B3.b3ComputeHullExtent;
import static org.box3d4j.B3.b3ComputeHullMass;
import static org.box3d4j.B3.b3ComputeHullProjectedArea;
import static org.box3d4j.B3.b3CreateCone;
import static org.box3d4j.B3.b3CreateCylinder;
import static org.box3d4j.B3.b3CreateHull;
import static org.box3d4j.B3.b3CreateRock;
import static org.box3d4j.B3.b3FindHullSupportFace;
import static org.box3d4j.B3.b3FindHullSupportVertex;
import static org.box3d4j.B3.b3HashHullData;
import static org.box3d4j.B3.b3MakeBoxHull;
import static org.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.box3d4j.B3.b3Neg;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3RayCastHull;
import static org.box3d4j.B3.b3ScaleBox;
import static org.box3d4j.B3.b3Vec3_axisX;
import static org.box3d4j.B3.b3Vec3_axisY;
import static org.box3d4j.B3.b3Vec3_one;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class HullParityTest {
    @Test
    void boxTopologyPropertiesHashScalingAndRayCastMatchUpstreamBitForBit() throws Exception {
        List<String> lines = new ArrayList<>();
        b3HullData box = b3MakeBoxHull(1, 2, 3).base;
        addHull(lines, "box", box);
        lines.add(format("support %d %d %d", b3FindHullSupportVertex(box, b3Vec3_one),
                b3FindHullSupportFace(box, b3Vec3_axisX), b3FindHullSupportFace(box, b3Neg(b3Vec3_axisY))));

        b3Quat q = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.37f);
        b3Transform transform = new b3Transform(new b3Vec3(4, -2, 1), q);
        b3HullData transformed = b3MakeTransformedBoxHull(1, 2, 3, transform).base;
        addHull(lines, "xf", transformed);
        b3MassData mass = b3ComputeHullMass(transformed, 2.5f);
        lines.add(format("mass %08x %08x %08x %08x", bits(mass.mass), bits(mass.center.x),
                bits(mass.inertia.cx.x), bits(mass.inertia.cz.z)));
        addCast(lines, "ray", b3RayCastHull(transformed,
                new b3RayCastInput(new b3Vec3(-10, -2, 1), new b3Vec3(20, 0, 0), 1)));
        addCast(lines, "inside", b3RayCastHull(transformed,
                new b3RayCastInput(new b3Vec3(4, -2, 1), new b3Vec3(1, 0, 0), 1)));

        b3Vec3 halfWidths = new b3Vec3(1, 2, 3);
        b3Transform scaleTransform = new b3Transform(new b3Vec3(1, 2, 3), b3Quat_identity);
        b3ScaleBox(halfWidths, scaleTransform, new b3Vec3(-2, 3, 0.5f), 0.02f);
        addVec(lines, "scaledH", halfWidths);
        addVec(lines, "scaledP", scaleTransform.p);
        lines.add(format("scaledQ %08x %08x %08x %08x", bits(scaleTransform.q.v.x),
                bits(scaleTransform.q.v.y), bits(scaleTransform.q.v.z), bits(scaleTransform.q.s)));

        b3Vec3[] cubePoints = {
                new b3Vec3(1, 1, 1), new b3Vec3(-1, 1, 1), new b3Vec3(-1, -1, 1), new b3Vec3(1, -1, 1),
                new b3Vec3(1, 1, -1), new b3Vec3(-1, 1, -1), new b3Vec3(-1, -1, -1), new b3Vec3(1, -1, -1)
        };
        b3HullData genericCube = b3CreateHull(cubePoints, cubePoints.length, 8);
        addHull(lines, "quickCube", genericCube);
        b3HullData cubeClone = b3CloneHull(genericCube);
        lines.add(format("clone %d %016x", b3CompareHullData(genericCube, cubeClone) ? 1 : 0,
                b3HashHullData(cubeClone)));
        addHull(lines, "reflected",
                b3CloneAndTransformHull(genericCube, transform, new b3Vec3(-2, 0.5f, 1.5f)));
        b3ShapeExtent extent = b3ComputeHullExtent(genericCube, new b3Vec3(0.25f, -0.5f, 0.75f));
        lines.add(format("extent %08x %08x %08x %08x", bits(extent.minExtent), bits(extent.maxExtent.x),
                bits(extent.maxExtent.y), bits(extent.maxExtent.z)));
        lines.add(format("projected %08x %08x", bits(b3ComputeHullProjectedArea(genericCube, b3Vec3_axisX)),
                bits(b3ComputeHullProjectedArea(genericCube, new b3Vec3(1, 2, 3)))));
        b3PlaneResult planeResult = new b3PlaneResult();
        int planeCount = b3CollideMoverAndHull(planeResult, genericCube,
                new b3Capsule(new b3Vec3(1.5f, 0, 0), new b3Vec3(1.5f, 0.5f, 0), 0.75f));
        lines.add(format("mover %d %08x %08x %08x %08x %08x %08x %08x", planeCount,
                bits(planeResult.plane.normal.x), bits(planeResult.plane.normal.y),
                bits(planeResult.plane.normal.z),
                bits(planeResult.plane.offset), bits(planeResult.point.x), bits(planeResult.point.y),
                bits(planeResult.point.z)));
        b3Vec3[] tetraPoints = { new b3Vec3(), new b3Vec3(1, 0, 0), new b3Vec3(0, 1, 0),
                new b3Vec3(0, 0, 1) };
        addHull(lines, "tetra", b3CreateHull(tetraPoints, tetraPoints.length, 4));
        addHull(lines, "cylinder", b3CreateCylinder(2, 1.25f, -0.5f, 6));
        addHull(lines, "cone", b3CreateCone(2, 1.25f, 0.5f, 6));
        addHull(lines, "rock", b3CreateRock(2));
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static void addHull(List<String> lines, String label, b3HullData hull) {
        lines.add(format("%sMeta %016x %d %016x %d %d %d %d %d %d %d %d", label, hull.version,
                hull.byteCount, hull.hash, hull.vertexCount, hull.edgeCount, hull.faceCount,
                hull.vertexOffset,
                hull.pointOffset, hull.edgeOffset, hull.faceOffset, hull.planeOffset));
        lines.add(format("%sProps %08x %08x %08x", label, bits(hull.surfaceArea), bits(hull.volume),
                bits(hull.innerRadius)));
        addVec(lines, "lower", hull.aabb.lowerBound);
        addVec(lines, "upper", hull.aabb.upperBound);
        addVec(lines, "center", hull.center);
        addVec(lines, "inertiaX", hull.centralInertia.cx);
        addVec(lines, "inertiaY", hull.centralInertia.cy);
        addVec(lines, "inertiaZ", hull.centralInertia.cz);
        for (int i = 0; i < hull.vertexCount; ++i) {
            b3Vec3 p = hull.points[i];
            lines.add(format("v %d %d %08x %08x %08x", i, hull.vertices[i].edge, bits(p.x), bits(p.y),
                    bits(p.z)));
        }
        for (int i = 0; i < hull.edgeCount; ++i) {
            b3HullHalfEdge e = hull.edges[i];
            lines.add(format("e %d %d %d %d %d", i, e.next, e.twin, e.origin, e.face));
        }
        for (int i = 0; i < hull.faceCount; ++i) {
            b3Plane p = hull.planes[i];
            lines.add(format("f %d %d %08x %08x %08x %08x", i, hull.faces[i].edge,
                    bits(p.normal.x), bits(p.normal.y), bits(p.normal.z), bits(p.offset)));
        }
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
        Path probe = outputDir.resolve("box3d_hull_probe");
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
        command.add(root.resolve("tools/parity/box3d_hull_probe.c").toString());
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
