package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateHeightField;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3RayCastHeightField;
import static org.ngengine.box3d4j.B3.b3ShapeCastHeightField;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Direct translations of the current native height-field front/back cast regressions.
 */
final class CurrentHeightFieldWindingTest {
    @Test
    void ShapeCastBackside() {
        verify(false, false);
    }

    @Test
    void ShapeCastClockwiseWinding() {
        verify(true, false);
    }

    @Test
    void RayCastBackside() {
        verify(false, true);
    }

    @Test
    void RayCastClockwiseWinding() {
        verify(true, true);
    }

    private static void verify(boolean clockwise, boolean ray) {
        b3HeightFieldDef def = new b3HeightFieldDef();
        def.heights = new float[9];
        def.countX = 3;
        def.countZ = 3;
        def.materialIndices = new byte[] { 1, 0, 0, 0 };
        def.scale = b3Vec3_one;
        def.globalMinimumHeight = -1;
        def.globalMaximumHeight = 1;
        def.clockwiseWinding = clockwise;
        b3HeightFieldData field = b3CreateHeightField(def);
        try {
            float sign = clockwise ? -1 : 1;
            b3CastOutput hit = cast(field, ray, 5 * sign, -10 * sign);
            assertTrue(hit.hit);
            assertEquals(ray ? 0.5f : 0.48f, hit.fraction, ray ? 1e-3f : 1e-2f);
            assertTrue(sign * hit.normal.y > 0.99f);
            assertTrue(hit.triangleIndex == 0 || hit.triangleIndex == 1);
            assertEquals(1, hit.materialIndex);
            assertFalse(cast(field, ray, -5 * sign, 10 * sign).hit);
        } finally {
            b3DestroyHeightField(field);
        }
    }

    private static b3CastOutput cast(b3HeightFieldData field, boolean ray, float y, float dy) {
        b3Vec3 origin = new b3Vec3(0.3f, y, 0.25f);
        b3Vec3 translation = new b3Vec3(0, dy, 0);
        if (ray) {
            return b3RayCastHeightField(field, new b3RayCastInput(origin, translation, 1));
        }
        b3ShapeCastInput input = new b3ShapeCastInput();
        input.proxy = new b3ShapeProxy(new b3Vec3[] { origin }, 1, 0.2f);
        input.translation = translation;
        input.maxFraction = 1;
        return b3ShapeCastHeightField(field, input);
    }
}
