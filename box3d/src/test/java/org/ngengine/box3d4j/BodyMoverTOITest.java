package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_TimeOfImpactMover;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3_hullShape;
import static org.ngengine.box3d4j.B3.b3_sphereShape;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.junit.jupiter.api.Test;

/**
 * Inputs and exact outputs captured from the eleven upstream mover TOI subtests.
 */
final class BodyMoverTOITest {
    @Test
    void moverTOIHitsBox() throws Exception {
        verify(0);
    }

    @Test
    void moverTOISeparated() throws Exception {
        verify(1);
    }

    @Test
    void moverTOIOverlapped() throws Exception {
        verify(2);
    }

    @Test
    void moverTOIClosestShape() throws Exception {
        verify(3);
    }

    @Test
    void moverTOIKeepsHitAfterMiss() throws Exception {
        verify(4);
    }

    @Test
    void moverTOIMoverOffset() throws Exception {
        verify(5);
    }

    @Test
    void moverTOIRotatingBody() throws Exception {
        verify(6);
    }

    @Test
    void moverTOIFarFromOrigin() throws Exception {
        verify(7);
    }

    @Test
    void moverTOIFilter() throws Exception {
        verify(8);
    }

    @Test
    void moverTOIOverlapSkipsShape() throws Exception {
        verify(9);
    }

    @Test
    void moverTOIMatchesSweep() throws Exception {
        verify(10);
    }

    private static void verify(int selectedGroup) throws Exception {
        ByteBuffer fixture;
        try (InputStream input = BodyMoverTOITest.class.getResourceAsStream("body-mover-toi.bin")) {
            assertNotNull(input);
            fixture = ByteBuffer.wrap(input.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        int count = fixture.getInt();
        int verified = 0;
        assertEquals(2013, count);
        for (int sample = 0; sample < count; sample++) {
            int group = fixture.getInt();
            int shapeCount = fixture.getInt();
            if (group != selectedGroup) {
                fixture.position(fixture.position() + 32 * shapeCount + 156);
                continue;
            }
            int[] types = new int[shapeCount];
            float[][] shapes = new float[shapeCount][7];
            for (int i = 0; i < shapeCount; i++) {
                types[i] = fixture.getInt();
                for (int axis = 0; axis < 7; axis++) {
                    shapes[i][axis] = fixture.getFloat();
                }
            }
            b3Vec3 origin = vec(fixture);
            b3Capsule mover = new b3Capsule(vec(fixture), vec(fixture), fixture.getFloat());
            b3Vec3 translation = vec(fixture);
            b3QueryFilter filter = new b3QueryFilter();
            filter.categoryBits = fixture.getLong();
            filter.maskBits = fixture.getLong();
            b3WorldTransform first = transform(fixture);
            b3WorldTransform second = transform(fixture);
            float fraction = fixture.getFloat();
            b3Vec3 point = vec(fixture);
            b3Vec3 normal = vec(fixture);
            int hit = fixture.getInt();
            b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
            try {
                b3BodyId body = b3CreateBody(world, b3DefaultBodyDef());
                b3ShapeId[] ids = new b3ShapeId[shapeCount];
                for (int i = shapeCount - 1; i >= 0; i--) {
                    float[] data = shapes[i];
                    b3Vec3 center = new b3Vec3(data[0], data[1], data[2]);
                    if (types[i] == b3_hullShape) {
                        ids[i] = b3CreateHullShape(body, b3DefaultShapeDef(),
                                b3MakeOffsetBoxHull(data[3], data[4], data[5], center).base);
                    } else {
                        assertEquals(b3_sphereShape, types[i]);
                        ids[i] = b3CreateSphereShape(body, b3DefaultShapeDef(),
                                new b3Sphere(center, data[3]));
                    }
                }
                b3BodyTOIResult result = b3Body_TimeOfImpactMover(body, new b3Pos(origin), mover,
                        translation, filter, first, second);
                String context = "sample=" + sample;
                assertEquals(Float.floatToRawIntBits(fraction), Float.floatToRawIntBits(result.fraction),
                        context);
                assertVec(point, B3.b3ToVec3(result.point), context + " point");
                assertVec(normal, result.normal, context + " normal");
                if (hit < 0) {
                    assertEquals(0, result.shapeId.index1, context);
                } else {
                    assertEquals(ids[hit].index1, result.shapeId.index1, context);
                    assertEquals(ids[hit].generation, result.shapeId.generation, context);
                    assertEquals(world.index1 - 1, result.shapeId.world0, context);
                }
                verified++;
            } finally {
                b3DestroyWorld(world);
            }
        }
        assertEquals(
                selectedGroup == 10 ? 2000
                        : selectedGroup == 3 || selectedGroup == 5 || selectedGroup == 6 ? 2 : 1,
                verified);
        assertFalse(fixture.hasRemaining());
    }

    private static b3Vec3 vec(ByteBuffer bytes) {
        return new b3Vec3(bytes.getFloat(), bytes.getFloat(), bytes.getFloat());
    }

    private static b3WorldTransform transform(ByteBuffer bytes) {
        return new b3WorldTransform(new b3Pos(vec(bytes)),
                new b3Quat(bytes.getFloat(), bytes.getFloat(), bytes.getFloat(), bytes.getFloat()));
    }

    private static void assertVec(b3Vec3 expected, b3Vec3 actual, String context) {
        assertEquals(Float.floatToRawIntBits(expected.x), Float.floatToRawIntBits(actual.x), context + " x");
        assertEquals(Float.floatToRawIntBits(expected.y), Float.floatToRawIntBits(actual.y), context + " y");
        assertEquals(Float.floatToRawIntBits(expected.z), Float.floatToRawIntBits(actual.z), context + " z");
    }
}
