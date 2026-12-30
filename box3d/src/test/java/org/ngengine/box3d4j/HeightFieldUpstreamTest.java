package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_HEIGHT_FIELD_HOLE;
import static org.ngengine.box3d4j.B3.B3_HEIGHT_FIELD_VERSION;
import static org.ngengine.box3d4j.B3.b3CreateGrid;
import static org.ngengine.box3d4j.B3.b3CreateHeightField;
import static org.ngengine.box3d4j.B3.b3CreateWave;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3DumpHeightData;
import static org.ngengine.box3d4j.B3.b3GetHeightFieldCompressedHeights;
import static org.ngengine.box3d4j.B3.b3GetHeightFieldMaterialIndices;
import static org.ngengine.box3d4j.B3.b3GetHeightFieldTriangle;
import static org.ngengine.box3d4j.B3.b3LoadHeightField;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3OverlapHeightField;
import static org.ngengine.box3d4j.B3.b3RayCastHeightField;
import static org.ngengine.box3d4j.B3.b3ShapeCast;
import static org.ngengine.box3d4j.B3.b3ShapeCastHeightField;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * Direct translation of all enabled subtests in the pinned upstream test_height_field.c.
 */
final class HeightFieldUpstreamTest {
    private static final float FLOAT_EPSILON = Math.ulp(1.0f);

    @Test
    void heightFieldCreate() {
        b3HeightFieldData heightField = b3CreateGrid(4, 4, b3Vec3_one, false);
        try {
            assertEquals(4, heightField.rowCount);
            assertEquals(4, heightField.columnCount);
            assertFalse(heightField.clockwise);
            assertEquals(B3_HEIGHT_FIELD_VERSION, heightField.version);
            assertVec(b3Vec3_zero, heightField.aabb.lowerBound, FLOAT_EPSILON);
            assertVec(new b3Vec3(3, 0, 3), heightField.aabb.upperBound,
                    FLOAT_EPSILON);
        } finally {
            b3DestroyHeightField(heightField);
        }
    }

    @Test
    void heightFieldTriangleIndex() {
        int rowCount = 4;
        int columnCount = 5;
        b3HeightFieldData heightField = b3CreateGrid(rowCount, columnCount,
                b3Vec3_one, false);
        try {
            int triangleCount = 2 * (rowCount - 1) * (columnCount - 1);
            for (int triangleIndex = 0; triangleIndex < triangleCount; ++triangleIndex) {
                int quadIndex = triangleIndex >> 1;
                int sub = triangleIndex & 1;
                int row = quadIndex / (columnCount - 1);
                int column = quadIndex - row * (columnCount - 1);
                int index11 = row * columnCount + column;
                int index12 = index11 + 1;
                int index21 = (row + 1) * columnCount + column;
                int index22 = index21 + 1;
                b3Triangle triangle = b3GetHeightFieldTriangle(heightField, triangleIndex);
                if (sub == 0) {
                    assertEquals(index11, triangle.i1, "triangle=" + triangleIndex);
                    assertEquals(index21, triangle.i2, "triangle=" + triangleIndex);
                    assertEquals(index12, triangle.i3, "triangle=" + triangleIndex);
                } else {
                    assertEquals(index22, triangle.i1, "triangle=" + triangleIndex);
                    assertEquals(index12, triangle.i2, "triangle=" + triangleIndex);
                    assertEquals(index21, triangle.i3, "triangle=" + triangleIndex);
                }
            }
        } finally {
            b3DestroyHeightField(heightField);
        }
    }

    @Test
    void heightFieldWinding() {
        b3HeightFieldDef def = flatDef(3, 3);
        def.clockwiseWinding = false;
        b3HeightFieldData counterClockwise = b3CreateHeightField(def);
        def.clockwiseWinding = true;
        b3HeightFieldData clockwise = b3CreateHeightField(def);
        try {
            b3Vec3 normalA = triangleNormal(b3GetHeightFieldTriangle(counterClockwise, 0));
            b3Vec3 normalB = triangleNormal(b3GetHeightFieldTriangle(clockwise, 0));
            assertVec(new b3Vec3(0, 1, 0), normalA, FLOAT_EPSILON);
            assertVec(new b3Vec3(0, -1, 0), normalB, FLOAT_EPSILON);
        } finally {
            b3DestroyHeightField(counterClockwise);
            b3DestroyHeightField(clockwise);
        }
    }

    @Test
    void rayCastFlatField() {
        b3HeightFieldData heightField = b3CreateHeightField(flatDef(4, 4));
        try {
            b3RayCastInput input = new b3RayCastInput(new b3Vec3(1.25f, 10, 1.25f),
                    new b3Vec3(0, -20, 0), 1.0f);
            b3CastOutput output = b3RayCastHeightField(heightField, input);
            assertTrue(output.hit);
            assertEquals(0.5f, output.fraction, 1e-5f);
            assertVec(new b3Vec3(0, 1, 0), output.normal, 1e-5f);
        } finally {
            b3DestroyHeightField(heightField);
        }
    }

    @Test
    void overlapAtSurface() {
        b3HeightFieldData heightField = b3CreateGrid(4, 4, b3Vec3_one, false);
        try {
            b3ShapeProxy above = new b3ShapeProxy(
                    new b3Vec3[] { new b3Vec3(1.5f, 1, 1.5f) }, 1, 0.5f);
            assertFalse(b3OverlapHeightField(heightField, b3Transform_identity, above));
            b3ShapeProxy through = new b3ShapeProxy(
                    new b3Vec3[] { new b3Vec3(1.5f, 0, 1.5f) }, 1, 0.5f);
            assertTrue(b3OverlapHeightField(heightField, b3Transform_identity, through));
        } finally {
            b3DestroyHeightField(heightField);
        }
    }

    @Test
    void fileRoundtrip(@TempDir Path directory) throws Exception {
        float[] heights = { 0.0f, 0.5f, -0.3f, 0.1f, 0.0f, 0.0f, 0.0f, 0.2f, 0.0f };
        byte[] materials = { 0, (byte) B3_HEIGHT_FIELD_HOLE, 1, 2 };
        b3HeightFieldDef def = new b3HeightFieldDef();
        def.heights = heights;
        def.materialIndices = materials;
        def.scale = new b3Vec3(1.5f, 2.0f, 0.75f);
        def.countX = 3;
        def.countZ = 3;
        def.globalMinimumHeight = -1.0f;
        def.globalMaximumHeight = 1.0f;
        def.clockwiseWinding = true;
        Path path = directory.resolve("test_height_field_roundtrip.dat");
        b3DumpHeightData(def, path.toString());
        assertTrue(Files.exists(path));
        b3HeightFieldData loaded = b3LoadHeightField(path.toString());
        try {
            assertNotNull(loaded);
            assertEquals(def.countZ, loaded.rowCount);
            assertEquals(def.countX, loaded.columnCount);
            assertEquals(def.clockwiseWinding, loaded.clockwise);
            assertVec(def.scale, loaded.scale, FLOAT_EPSILON);
            assertEquals(def.globalMinimumHeight, loaded.minHeight, FLOAT_EPSILON);
            assertEquals(def.globalMaximumHeight, loaded.maxHeight, FLOAT_EPSILON);
            for (int i = 0; i < materials.length; ++i) {
                assertEquals(materials[i], b3GetHeightFieldMaterialIndices(loaded)[i]);
            }
            float quantum = (def.globalMaximumHeight - def.globalMinimumHeight) / 65535.0f;
            char[] compressed = b3GetHeightFieldCompressedHeights(loaded);
            for (int i = 0; i < heights.length; ++i) {
                float recovered = loaded.minHeight + loaded.heightScale * compressed[i];
                assertEquals(heights[i], recovered, 2.0f * quantum, "height=" + i);
            }
        } finally {
            b3DestroyHeightField(loaded);
        }
    }

    @Test
    void shapeCastVerticalStraddle() {
        b3HeightFieldDef def = flatDef(3, 3);
        def.materialIndices = new byte[] { 0, (byte) B3_HEIGHT_FIELD_HOLE,
                (byte) B3_HEIGHT_FIELD_HOLE, (byte) B3_HEIGHT_FIELD_HOLE };
        b3HeightFieldData heightField = b3CreateHeightField(def);
        try {
            assertVerticalShapeCast(heightField, new b3Vec3(1.05f, 10, 0.5f),
                    0.4852098f);
            assertVerticalShapeCast(heightField, new b3Vec3(0.5f, 10, 1.05f),
                    0.4852098f);
            assertVerticalShapeCast(heightField, new b3Vec3(1.05f, 10, 1.05f),
                    0.4854226f);
        } finally {
            b3DestroyHeightField(heightField);
        }
    }

    @Test
    void shapeCastBruteForce() {
        b3HeightFieldData heightField = b3CreateWave(10, 10,
                new b3Vec3(2.0f, 1.5f, 2.0f), 0.1f, 0.03333f, false);
        try {
            b3ShapeCastInput repro = shapeCastInput(
                    new b3Vec3(14.5f, 4.0f, 11.913f), 0.2f,
                    new b3Vec3(0, -8.0f, 6.397f));
            b3CastOutput gridRepro = b3ShapeCastHeightField(heightField, repro);
            b3CastOutput bruteRepro = bruteForceShapeCast(heightField, repro);
            assertTrue(bruteRepro.hit);
            assertEquals(bruteRepro.hit, gridRepro.hit);
            assertEquals(bruteRepro.fraction, gridRepro.fraction, 2e-3f);

            float[] radii = { 0.15f, 0.4f, 0.9f };
            b3Vec3[] deltas = {
                    new b3Vec3(0, -8, 0), new b3Vec3(0, -8, 6.4f),
                    new b3Vec3(5.1f, -8, 0), new b3Vec3(0, -8, -6.4f),
                    new b3Vec3(-5.1f, -8, 0), new b3Vec3(6, -8, 5),
                    new b3Vec3(-7, -8, 4), new b3Vec3(9, -3, -9)
            };
            int failures = 0;
            StringBuilder details = new StringBuilder();
            for (int xi = 0; xi < 5; ++xi) {
                for (int zi = 0; zi < 5; ++zi) {
                    b3Vec3 origin = new b3Vec3(1 + 4 * xi + 0.05f, 4,
                            1 + 4 * zi + 0.05f);
                    for (b3Vec3 delta : deltas) {
                        for (float radius : radii) {
                            b3ShapeCastInput input = shapeCastInput(origin, radius, delta);
                            b3CastOutput grid = b3ShapeCastHeightField(heightField, input);
                            b3CastOutput brute = bruteForceShapeCast(heightField, input);
                            if (grid.hit != brute.hit ||
                                    (brute.hit && Math.abs(grid.fraction - brute.fraction) > 2e-3f)) {
                                failures += 1;
                                details.append("origin=").append(origin)
                                        .append(" delta=").append(delta).append(" radius=")
                                        .append(radius).append(" grid=").append(grid.fraction)
                                        .append(" brute=").append(brute.fraction).append('\n');
                            }
                        }
                    }
                }
            }
            assertEquals(0, failures, details.toString());
        } finally {
            b3DestroyHeightField(heightField);
        }
    }

    @Test
    void rayCastBruteForce() {
        b3HeightFieldData heightField = b3CreateWave(10, 10,
                new b3Vec3(2.0f, 1.5f, 2.0f), 0.1f, 0.03333f, false);
        try {
            b3Vec3[] deltas = {
                    new b3Vec3(0, -8, 0), new b3Vec3(0, -8, 12),
                    new b3Vec3(12, -8, 0), new b3Vec3(0, -8, -12),
                    new b3Vec3(-12, -8, 0), new b3Vec3(14, -8, 11),
                    new b3Vec3(-13, -8, 9), new b3Vec3(16, -4, -15)
            };
            int failures = 0;
            StringBuilder details = new StringBuilder();
            for (int xi = 0; xi < 5; ++xi) {
                for (int zi = 0; zi < 5; ++zi) {
                    b3Vec3 origin = new b3Vec3(1 + 4 * xi + 0.05f, 4,
                            1 + 4 * zi + 0.05f);
                    for (b3Vec3 delta : deltas) {
                        b3RayCastInput input = new b3RayCastInput(origin, delta, 1.0f);
                        b3CastOutput grid = b3RayCastHeightField(heightField, input);
                        b3CastOutput brute = bruteForceRayCast(heightField, input);
                        if (grid.hit != brute.hit ||
                                (brute.hit && Math.abs(grid.fraction - brute.fraction) > 1e-4f)) {
                            failures += 1;
                            details.append("origin=").append(origin)
                                    .append(" delta=").append(delta)
                                    .append(" grid=").append(grid.fraction)
                                    .append(" brute=").append(brute.fraction).append('\n');
                        }
                    }
                }
            }
            assertEquals(0, failures, details.toString());
        } finally {
            b3DestroyHeightField(heightField);
        }
    }

    private static b3HeightFieldDef flatDef(int countX, int countZ) {
        b3HeightFieldDef def = new b3HeightFieldDef();
        def.heights = new float[countX * countZ];
        def.materialIndices = new byte[(countX - 1) * (countZ - 1)];
        def.scale = b3Vec3_one.copy();
        def.countX = countX;
        def.countZ = countZ;
        def.globalMinimumHeight = -1.0f;
        def.globalMaximumHeight = 1.0f;
        return def;
    }

    private static b3Vec3 triangleNormal(b3Triangle triangle) {
        return b3Normalize(b3Cross(b3Sub(triangle.vertices[1], triangle.vertices[0]),
                b3Sub(triangle.vertices[2], triangle.vertices[0])));
    }

    private static void assertVerticalShapeCast(b3HeightFieldData heightField,
            b3Vec3 center, float fraction) {
        b3ShapeCastInput input = shapeCastInput(center, 0.3f, new b3Vec3(0, -20, 0));
        b3CastOutput output = b3ShapeCastHeightField(heightField, input);
        assertTrue(output.hit);
        assertEquals(fraction, output.fraction, 2e-3f);
    }

    private static b3ShapeCastInput shapeCastInput(b3Vec3 origin, float radius,
            b3Vec3 translation) {
        b3ShapeCastInput input = new b3ShapeCastInput();
        input.proxy = new b3ShapeProxy(new b3Vec3[] { origin.copy() }, 1, radius);
        input.translation = translation.copy();
        input.maxFraction = 1.0f;
        input.canEncroach = false;
        return input;
    }

    private static b3CastOutput bruteForceShapeCast(b3HeightFieldData heightField,
            b3ShapeCastInput input) {
        b3CastOutput best = new b3CastOutput();
        float bestFraction = input.maxFraction;
        for (int triangleIndex = 0; triangleIndex < heightField.flags.length; ++triangleIndex) {
            int cellIndex = triangleIndex >> 1;
            if ((heightField.materialIndices[cellIndex] & 0xFF) == B3_HEIGHT_FIELD_HOLE) {
                continue;
            }
            b3Triangle triangle = b3GetHeightFieldTriangle(heightField, triangleIndex);
            b3ShapeCastPairInput pair = new b3ShapeCastPairInput();
            pair.proxyA = new b3ShapeProxy(triangle.vertices, 3, 0.0f);
            pair.proxyB = input.proxy;
            pair.transform = b3Transform_identity.copy();
            pair.translationB = input.translation.copy();
            pair.maxFraction = bestFraction;
            pair.canEncroach = input.canEncroach;
            b3CastOutput output = b3ShapeCast(pair);
            if (output.hit && output.fraction < bestFraction) {
                bestFraction = output.fraction;
                best = output;
                best.triangleIndex = triangleIndex;
            }
        }
        return best;
    }

    private static b3CastOutput bruteForceRayCast(b3HeightFieldData heightField,
            b3RayCastInput input) {
        b3CastOutput best = new b3CastOutput();
        float bestFraction = input.maxFraction;
        for (int triangleIndex = 0; triangleIndex < heightField.flags.length; ++triangleIndex) {
            int cellIndex = triangleIndex >> 1;
            if ((heightField.materialIndices[cellIndex] & 0xFF) == B3_HEIGHT_FIELD_HOLE) {
                continue;
            }
            b3Triangle triangle = b3GetHeightFieldTriangle(heightField, triangleIndex);
            float fraction = B3MeshPort.intersectRayTriangle(input.origin, input.translation,
                    triangle.vertices[0], triangle.vertices[1], triangle.vertices[2]);
            if (fraction < bestFraction) {
                bestFraction = fraction;
                best.hit = true;
                best.fraction = fraction;
                best.triangleIndex = triangleIndex;
            }
        }
        return best;
    }

    private static void assertVec(b3Vec3 expected, b3Vec3 actual, float tolerance) {
        assertEquals(expected.x, actual.x, tolerance, "x");
        assertEquals(expected.y, actual.y, tolerance, "y");
        assertEquals(expected.z, actual.z, tolerance, "z");
    }
}
