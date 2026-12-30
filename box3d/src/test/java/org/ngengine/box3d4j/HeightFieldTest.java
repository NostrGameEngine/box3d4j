package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_HEIGHT_FIELD_HOLE;
import static org.ngengine.box3d4j.B3.B3_HEIGHT_FIELD_VERSION;
import static org.ngengine.box3d4j.B3.b3CollideMoverAndHeightField;
import static org.ngengine.box3d4j.B3.b3ComputeHeightFieldAABB;
import static org.ngengine.box3d4j.B3.b3CreateGrid;
import static org.ngengine.box3d4j.B3.b3CreateHeightField;
import static org.ngengine.box3d4j.B3.b3CreateWave;
import static org.ngengine.box3d4j.B3.b3DumpHeightData;
import static org.ngengine.box3d4j.B3.b3GetHeightFieldMaterial;
import static org.ngengine.box3d4j.B3.b3GetHeightFieldTriangle;
import static org.ngengine.box3d4j.B3.b3LoadHeightField;
import static org.ngengine.box3d4j.B3.b3OverlapHeightField;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3QueryHeightField;
import static org.ngengine.box3d4j.B3.b3RayCastHeightField;
import static org.ngengine.box3d4j.B3.b3ShapeCastHeightField;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

final class HeightFieldTest {
    @Test
    void waveUsesNativeDeterministicSine() {
        b3HeightFieldData cycles = b3CreateWave(3, 3, new b3Vec3(1.5f, .75f, 1.25f), 2, 1, false);
        assertEquals(0.0f, cycles.aabb.lowerBound.y);
        assertEquals(0.0f, cycles.aabb.upperBound.y);
        for (char height : cycles.compressedHeights) {
            assertEquals(32767, height);
        }

        // Native b3CreateWave at 804557e uses b3ComputeCosSin.
        b3HeightFieldData oblique = b3CreateWave(4, 6, new b3Vec3(1.625f, .75f, 1.25f),
                2.25f, 1.125f, false);
        assertArrayEquals(new char[] {
                32767, 32767, 32767, 32767, 32767, 32767,
                32767, 32858, 32895, 32858, 32767, 32676,
                32767, 32767, 32767, 32767, 32767, 32767,
                32767, 32676, 32639, 32676, 32767, 32858
        }, oblique.compressedHeights);
    }

    @Test
    void genericHeightFieldQuantizesMaterialsTrianglesAndClockwiseWinding() {
        b3HeightFieldDef def = new b3HeightFieldDef();
        def.heights = new float[] { -1, 0, 1, 2, -0.5f, 0.5f };
        def.materialIndices = new byte[] { 2, (byte) B3_HEIGHT_FIELD_HOLE };
        def.scale = new b3Vec3(2, 3, 4);
        def.countX = 3;
        def.countZ = 2;
        def.globalMinimumHeight = -2;
        def.globalMaximumHeight = 2;
        b3HeightFieldData field = b3CreateHeightField(def);
        assertEquals(B3_HEIGHT_FIELD_VERSION, field.version);
        assertEquals(6, field.compressedHeights.length);
        assertEquals(2, field.materialIndices.length);
        assertEquals(2, b3GetHeightFieldMaterial(field, 0));
        assertThrows(IllegalArgumentException.class, () -> b3GetHeightFieldTriangle(field, 2));
        b3Triangle counterClockwise = b3GetHeightFieldTriangle(field, 0);

        def.clockwiseWinding = true;
        b3Triangle clockwise = b3GetHeightFieldTriangle(b3CreateHeightField(def), 0);
        assertEquals(counterClockwise.i1, clockwise.i1);
        assertEquals(counterClockwise.i2, clockwise.i3);
        assertEquals(counterClockwise.i3, clockwise.i2);
    }

    @Test
    void proceduralHeightFieldsPreserveTopologyHolesAndBounds() {
        b3HeightFieldData grid = b3CreateGrid(5, 6, new b3Vec3(1, 0.25f, 2), true);
        assertEquals(30, grid.compressedHeights.length);
        assertEquals(20, grid.materialIndices.length);
        assertEquals(B3_HEIGHT_FIELD_HOLE, grid.materialIndices[16] & 0xFF);
        assertEquals(5.0f, grid.aabb.upperBound.x);
        assertEquals(8.0f, grid.aabb.upperBound.z);
        b3HeightFieldData wave = b3CreateWave(5, 6, new b3Vec3(1, 0.25f, 2), 0.2f, 0.3f, false);
        assertTrue(wave.aabb.upperBound.y > wave.aabb.lowerBound.y);
        b3AABB transformed = b3ComputeHeightFieldAABB(wave,
                new b3Transform(new b3Vec3(2, 3, 4), b3Quat_identity));
        assertEquals(wave.aabb.lowerBound.x + 2.0f, transformed.lowerBound.x);
        assertEquals(wave.aabb.upperBound.z + 4.0f, transformed.upperBound.z);
    }

    @Test
    void heightFieldDdaCastsOverlapQueryAndMoverVisitExpectedCells() {
        b3HeightFieldData field = b3CreateGrid(5, 6, new b3Vec3(1, 0.25f, 2), true);
        b3CastOutput vertical = b3RayCastHeightField(field,
                new b3RayCastInput(new b3Vec3(1.2f, 2, 1.3f), new b3Vec3(0, -4, 0), 1));
        assertTrue(vertical.hit);
        // The procedural grid deliberately quantizes zero slightly below zero in [-256, 256].
        assertEquals(Float.intBitsToFloat(0x3f001000), vertical.fraction);
        assertTrue(b3RayCastHeightField(field,
                new b3RayCastInput(new b3Vec3(-1, 2, -1), new b3Vec3(8, -4, 10), 1)).hit);

        b3ShapeCastInput cast = new b3ShapeCastInput();
        cast.proxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3(1.2f, 2, 1.3f) }, 1, 0.2f);
        cast.translation = new b3Vec3(0, -4, 0);
        cast.maxFraction = 1;
        assertTrue(b3ShapeCastHeightField(field, cast).hit);
        assertTrue(b3OverlapHeightField(field, b3Transform_identity,
                new b3ShapeProxy(new b3Vec3[] { new b3Vec3(1.2f, 0.1f, 1.3f) }, 1, 0.2f)));

        int[] queryCount = { 0 };
        b3QueryHeightField(field, new b3AABB(new b3Vec3(0.5f, -0.1f, 0.5f), new b3Vec3(2.5f, 0.1f, 2.5f)),
                (b3Vec3 a, b3Vec3 b, b3Vec3 c, int index, Object context) -> {
                    queryCount[0] += 1;
                    return true;
                }, null);
        assertTrue(queryCount[0] > 0);
        assertTrue(b3CollideMoverAndHeightField(new b3PlaneResult[8], 8, field,
                new b3Capsule(new b3Vec3(1, 0.2f, 1), new b3Vec3(1.4f, 0.2f, 1.4f), 0.3f)) > 0);
    }

    @Test
    void heightDataTextRoundTripPreservesCanonicalField(@TempDir Path directory) throws Exception {
        b3HeightFieldDef def = new b3HeightFieldDef();
        def.heights = new float[] { -1.25f, 0.5f, 2.0f, 3.25f };
        def.materialIndices = new byte[] { 7 };
        def.scale = new b3Vec3(1, 2, 3);
        def.countX = 2;
        def.countZ = 2;
        def.globalMinimumHeight = -2;
        def.globalMaximumHeight = 4;
        def.clockwiseWinding = true;
        Path file = directory.resolve("height.txt");
        b3DumpHeightData(def, file.toString());
        String text = Files.readString(file);
        assertTrue(text.startsWith("2 2\n1.000000000 2.000000000 3.000000000\n"));
        b3HeightFieldData expected = b3CreateHeightField(def);
        b3HeightFieldData actual = b3LoadHeightField(file.toString());
        assertEquals(expected.hash, actual.hash);
        assertEquals(expected.byteCount, actual.byteCount);
        assertEquals(null, b3LoadHeightField(directory.resolve("missing.txt").toString()));
    }
}
