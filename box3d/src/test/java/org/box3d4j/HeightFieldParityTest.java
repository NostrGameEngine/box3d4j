package org.box3d4j;

import static org.box3d4j.B3.B3_HEIGHT_FIELD_HOLE;
import static org.box3d4j.B3.b3CollideMoverAndHeightField;
import static org.box3d4j.B3.b3CreateGrid;
import static org.box3d4j.B3.b3CreateHeightField;
import static org.box3d4j.B3.b3CreateWave;
import static org.box3d4j.B3.b3GetHeightFieldMaterial;
import static org.box3d4j.B3.b3GetHeightFieldTriangle;
import static org.box3d4j.B3.b3OverlapHeightField;
import static org.box3d4j.B3.b3QueryHeightField;
import static org.box3d4j.B3.b3RayCastHeightField;
import static org.box3d4j.B3.b3ShapeCastHeightField;
import static org.box3d4j.B3.b3Transform_identity;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class HeightFieldParityTest {
    @Test
    void quantizationLayoutHashAdjacencyWindingAndBuildersMatchUpstream() throws Exception {
        List<String> lines = new ArrayList<>();
        b3HeightFieldDef def = new b3HeightFieldDef();
        def.heights = new float[] { -1.5f, -0.2f, 0.8f, 2.0f, -1.0f, 0.1f, 1.2f, 1.8f, -0.5f, 0.4f, 1.5f,
                2.5f };
        def.materialIndices = new byte[] { 2, 3, (byte) B3_HEIGHT_FIELD_HOLE, 5, 7, 9 };
        def.scale = new b3Vec3(0.5f, 2.0f, 1.5f);
        def.countX = 4;
        def.countZ = 3;
        def.globalMinimumHeight = -2.0f;
        def.globalMaximumHeight = 2.0f;
        addHeightField(lines, "generic", b3CreateHeightField(def));
        def.clockwiseWinding = true;
        addHeightField(lines, "clockwise", b3CreateHeightField(def));
        b3HeightFieldData grid = b3CreateGrid(5, 6, new b3Vec3(1, 0.25f, 2), true);
        addHeightField(lines, "grid", grid);
        addInteractions(lines, grid);
        addHeightField(lines, "wave", b3CreateWave(5, 6, new b3Vec3(1, 0.25f, 2), 0.2f, 0.3f, true));
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static void addInteractions(List<String> lines, b3HeightFieldData hf) {
        addCast(lines, "vertical-ray", b3RayCastHeightField(hf,
                new b3RayCastInput(new b3Vec3(1.2f, 2, 1.3f), new b3Vec3(0, -4, 0), 1)));
        addCast(lines, "diagonal-ray", b3RayCastHeightField(hf,
                new b3RayCastInput(new b3Vec3(-1, 2, -1), new b3Vec3(8, -4, 10), 1)));
        b3ShapeCastInput cast = new b3ShapeCastInput();
        cast.proxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3(1.2f, 2, 1.3f) }, 1, 0.2f);
        cast.translation = new b3Vec3(0, -4, 0);
        cast.maxFraction = 1;
        addCast(lines, "shape", b3ShapeCastHeightField(hf, cast));
        b3Vec3 point = new b3Vec3(1.2f, 0.1f, 1.3f);
        b3ShapeProxy proxy = new b3ShapeProxy(new b3Vec3[] { point }, 1, 0.2f);
        boolean overlap = b3OverlapHeightField(hf, b3Transform_identity, proxy);
        point.y = 3.0f;
        lines.add(format("overlap %d %d", overlap ? 1 : 0,
                b3OverlapHeightField(hf, b3Transform_identity, proxy) ? 1 : 0));
        b3PlaneResult[] planes = new b3PlaneResult[8];
        int planeCount = b3CollideMoverAndHeightField(planes, 8, hf,
                new b3Capsule(new b3Vec3(1, 0.2f, 1), new b3Vec3(1.4f, 0.2f, 1.4f), 0.3f));
        lines.add(format("mover %d", planeCount));
        for (int i = 0; i < planeCount; ++i) {
            b3PlaneResult p = planes[i];
            lines.add(format("plane %d %08x %08x %08x %08x %08x %08x %08x", i,
                    bits(p.plane.normal.x), bits(p.plane.normal.y), bits(p.plane.normal.z),
                    bits(p.plane.offset),
                    bits(p.point.x), bits(p.point.y), bits(p.point.z)));
        }
        int[] count = { 0 };
        b3QueryHeightField(hf, new b3AABB(new b3Vec3(0.5f, -0.1f, 0.5f), new b3Vec3(2.5f, 0.1f, 2.5f)),
                (b3Vec3 a, b3Vec3 b, b3Vec3 c, int triangleIndex, Object context) -> {
                    lines.add(format("query %d %d %08x %08x %08x %08x %08x %08x %08x %08x %08x", count[0],
                            triangleIndex, bits(a.x), bits(a.y), bits(a.z), bits(b.x), bits(b.y), bits(b.z),
                            bits(c.x), bits(c.y), bits(c.z)));
                    count[0] += 1;
                    return true;
                }, null);
        lines.add(format("query-count %d", count[0]));
    }

    private static void addCast(List<String> lines, String label, b3CastOutput output) {
        lines.add(format("cast %s %d %08x %08x %08x %08x %08x %08x %08x %d %d %d", label,
                output.hit ? 1 : 0, bits(output.fraction), bits(output.point.x), bits(output.point.y),
                bits(output.point.z),
                bits(output.normal.x), bits(output.normal.y), bits(output.normal.z), output.iterations,
                output.triangleIndex, output.materialIndex));
    }

    private static void addHeightField(List<String> lines, String label, b3HeightFieldData hf) {
        lines.add(format(
                "hf %s %016x %d %016x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %d"
                        + " %d %d %d %d %d",
                label, hf.version, hf.byteCount, hf.hash, bits(hf.aabb.lowerBound.x),
                bits(hf.aabb.lowerBound.y),
                bits(hf.aabb.lowerBound.z), bits(hf.aabb.upperBound.x), bits(hf.aabb.upperBound.y),
                bits(hf.aabb.upperBound.z), bits(hf.minHeight), bits(hf.maxHeight), bits(hf.heightScale),
                bits(hf.scale.x), bits(hf.scale.y), bits(hf.scale.z), hf.columnCount, hf.rowCount,
                hf.heightsOffset, hf.materialOffset, hf.flagsOffset, hf.clockwise ? 1 : 0));
        for (int i = 0; i < hf.compressedHeights.length; ++i) {
            lines.add(format("height %d %d", i, (int) hf.compressedHeights[i]));
        }
        for (int i = 0; i < hf.materialIndices.length; ++i) {
            lines.add(format("cell %d %d %02x %02x", i, hf.materialIndices[i] & 0xFF,
                    hf.flags[2 * i] & 0xFF, hf.flags[2 * i + 1] & 0xFF));
        }
        for (int i = 0; i < hf.flags.length; ++i) {
            if ((hf.materialIndices[i >> 1] & 0xFF) == B3_HEIGHT_FIELD_HOLE) {
                continue;
            }
            b3Triangle t = b3GetHeightFieldTriangle(hf, i);
            lines.add(format("tri %d %d %d %d %02x %d %08x %08x %08x %08x %08x %08x %08x %08x %08x",
                    i, t.i1, t.i2, t.i3, t.flags, b3GetHeightFieldMaterial(hf, i),
                    bits(t.vertices[0].x), bits(t.vertices[0].y), bits(t.vertices[0].z),
                    bits(t.vertices[1].x), bits(t.vertices[1].y), bits(t.vertices[1].z),
                    bits(t.vertices[2].x), bits(t.vertices[2].y), bits(t.vertices[2].z)));
        }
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
        Path probe = outputDir.resolve("box3d_height_field_probe");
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
        command.add(root.resolve("tools/parity/box3d_height_field_probe.c").toString());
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
