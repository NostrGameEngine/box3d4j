package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import org.junit.jupiter.api.Test;

final class SimplexCopyTest {
    @Test
    void defaultStorageIsIndependentAndCopyDoesNotAliasEitherDirection() {
        b3Simplex original = new b3Simplex();
        original.count = 3;
        for (int i = 0; i < 4; i++) {
            b3SimplexVertex vertex = original.vertices[i];
            vertex.wA.set(i + 1, i + 2, i + 3);
            vertex.wB.set(i + 4, i + 5, i + 6);
            vertex.w.set(i + 7, i + 8, i + 9);
            vertex.a = i * .25f;
            vertex.indexA = i + 10;
            vertex.indexB = i + 20;
        }
        b3Simplex duplicate = original.copy();
        assertEquals(original.count, duplicate.count);
        assertNotSame(original.vertices, duplicate.vertices);
        for (int i = 0; i < 4; i++) {
            b3SimplexVertex a = original.vertices[i];
            b3SimplexVertex b = duplicate.vertices[i];
            assertNotSame(a, b);
            assertNotSame(a.wA, b.wA);
            assertNotSame(a.wB, b.wB);
            assertNotSame(a.w, b.w);
            assertEquals(a.wA.x, b.wA.x);
            assertEquals(a.wB.y, b.wB.y);
            assertEquals(a.w.z, b.w.z);
            assertEquals(a.a, b.a);
            assertEquals(a.indexA, b.indexA);
            assertEquals(a.indexB, b.indexB);
        }
        original.vertices[0].wA.x = 42;
        duplicate.vertices[1].wB.y = 99;
        assertEquals(1, duplicate.vertices[0].wA.x);
        assertEquals(6, original.vertices[1].wB.y);
    }

    @Test
    void sharedInputVectorsAndVerticesAreCopiedIndependently() {
        b3Simplex original = new b3Simplex();
        b3Vec3 shared = new b3Vec3(1, 2, 3);
        original.vertices[0].wA = shared;
        original.vertices[0].wB = shared;
        original.vertices[0].w = shared;
        original.vertices[1] = original.vertices[0];
        b3Simplex duplicate = original.copy();
        assertNotSame(duplicate.vertices[0], duplicate.vertices[1]);
        assertNotSame(duplicate.vertices[0].wA, duplicate.vertices[0].wB);
        assertNotSame(duplicate.vertices[0].wA, duplicate.vertices[0].w);
        duplicate.vertices[0].wA.x = 9;
        assertEquals(1, shared.x);
        assertEquals(1, duplicate.vertices[1].wA.x);
    }

    @Test
    void emptySimplexStillCopiesAllSlotsAndSpecialFloatBits() {
        b3Simplex original = new b3Simplex();
        original.count = 0;
        original.vertices[3].w.x = Float.intBitsToFloat(0x7fc01234);
        original.vertices[3].w.y = -0f;
        original.vertices[3].w.z = Float.POSITIVE_INFINITY;
        b3Simplex duplicate = original.copy();
        assertEquals(0, duplicate.count);
        assertEquals(0x7fc01234, Float.floatToRawIntBits(duplicate.vertices[3].w.x));
        assertEquals(0x80000000, Float.floatToRawIntBits(duplicate.vertices[3].w.y));
        assertEquals(Float.POSITIVE_INFINITY, duplicate.vertices[3].w.z);
        assertThrows(NullPointerException.class, () -> new b3Simplex((b3Simplex) null));
        assertThrows(NullPointerException.class, () -> new b3SimplexVertex((b3SimplexVertex) null));
    }

    @Test
    void copyConstructorsPreserveVirtualCopyMethods() {
        class VectorCopy extends b3Vec3 {
            @Override
            public b3Vec3 copy() {
                return new b3Vec3(9, 8, 7);
            }
        }
        class VertexCopy extends b3SimplexVertex {
            @Override
            public b3SimplexVertex copy() {
                b3SimplexVertex value = new b3SimplexVertex();
                value.indexA = 42;
                return value;
            }
        }
        b3SimplexVertex vertex = new b3SimplexVertex();
        vertex.wA = new VectorCopy();
        assertEquals(9, vertex.copy().wA.x);
        b3Simplex simplex = new b3Simplex();
        simplex.vertices[0] = new VertexCopy();
        assertEquals(42, simplex.copy().vertices[0].indexA);
    }

    @Test
    void simultaneousIndependentWorldsMatchSequentialResults() throws Exception {
        long first = simulate(.1f);
        long second = simulate(-.15f);
        ExecutorService workers = Executors.newFixedThreadPool(2);
        try {
            Future<Long> a = workers.submit(() -> simulate(.1f));
            Future<Long> b = workers.submit(() -> simulate(-.15f));
            assertEquals(first, a.get());
            assertEquals(second, b.get());
        } finally {
            workers.shutdownNow();
        }
    }

    private static long simulate(float offset) {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId floor = b3CreateBody(world, b3DefaultBodyDef());
            b3CreateHullShape(floor, b3DefaultShapeDef(), b3MakeBoxHull(2, .05f, 2).base);
            b3BodyDef definition = b3DefaultBodyDef();
            definition.type = b3_dynamicBody;
            definition.position = new b3Pos(offset, .4f, 0);
            b3BodyId moving = b3CreateBody(world, definition);
            b3CreateCapsuleShape(moving, b3DefaultShapeDef(), new b3Capsule(
                    new b3Vec3(0, -.12f, 0), new b3Vec3(0, .12f, 0), .08f));
            long hash = 1;
            for (int frame = 0; frame < 180; frame++) {
                b3World_Step(world, 1f / 240, 2);
                b3Pos p = b3Body_GetPosition(moving);
                hash = 31 * hash + Float.floatToRawIntBits((float) p.x);
                hash = 31 * hash + Float.floatToRawIntBits((float) p.y);
                hash = 31 * hash + Float.floatToRawIntBits((float) p.z);
            }
            return hash;
        } finally {
            b3DestroyWorld(world);
        }
    }
}
