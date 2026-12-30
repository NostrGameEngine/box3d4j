package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3ShapeCast;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

final class ShapeCastEncroachmentTest {
    @Test
    void recedingSweepMisses() {
        assertFalse(b3ShapeCast(input(0.002f, 1, 0)).hit);
    }

    @Test
    void tangentialSweepMisses() {
        assertFalse(b3ShapeCast(input(0.002f, 0, 2)).hit);
    }

    @Test
    void closingSweepHasContactNormal() {
        b3CastOutput hit = b3ShapeCast(input(0.002f, -1, 0));
        assertTrue(hit.hit);
        assertEquals(0, hit.fraction, Math.ulp(1.0f));
        assertEquals(1, hit.normal.x, 0.001f);
    }

    @Test
    void closingSweepRetainsHalfTheSlop() {
        b3CastOutput hit = b3ShapeCast(input(0.005f, -1, 0));
        assertTrue(hit.hit);
        assertEquals(0.0025f, hit.fraction, 0.0005f);
        assertEquals(1, hit.normal.x, 0.001f);
    }

    @Test
    void maximumFractionClipsTheRetainedGap() {
        b3ShapeCastPairInput cast = input(0.005f, -1, 0);
        cast.maxFraction = 0.002f;
        assertFalse(b3ShapeCast(cast).hit);
        cast.maxFraction = 0.003f;
        b3CastOutput hit = b3ShapeCast(cast);
        assertTrue(hit.hit);
        assertEquals(0.0025f, hit.fraction, 0.0005f);
    }

    @Test
    void grazingSweepCannotConsumeTheFreeGap() {
        assertFalse(b3ShapeCast(input(0.005f, -0.001f, 2)).hit);
    }

    @Test
    void defaultStartTouchingBehaviorIsPreserved() {
        b3ShapeCastPairInput cast = input(0.002f, 1, 0);
        cast.canEncroach = false;
        assertTrue(b3ShapeCast(cast).hit);
    }

    @Test
    void initialOverlapStillHits() {
        assertTrue(b3ShapeCast(input(-0.5f, 1, 0)).hit);
    }

    private static b3ShapeCastPairInput input(float gap, float dx, float dy) {
        b3ShapeCastPairInput cast = new b3ShapeCastPairInput();
        cast.proxyA = new b3ShapeProxy(new b3Vec3[] { new b3Vec3(-1, -1, 0),
                new b3Vec3(1, -1, 0), new b3Vec3(1, 1, 0), new b3Vec3(-1, 1, 0) }, 4, 0);
        cast.proxyB = new b3ShapeProxy(new b3Vec3[] { new b3Vec3(1 + gap, -1, 0),
                new b3Vec3(1 + gap, 1, 0) }, 2, 0);
        cast.transform = b3Transform_identity.copy();
        cast.translationB = new b3Vec3(dx, dy, 0);
        cast.maxFraction = 1;
        cast.canEncroach = true;
        return cast;
    }
}
