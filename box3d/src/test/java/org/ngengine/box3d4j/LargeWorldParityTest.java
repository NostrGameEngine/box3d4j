package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_IsAwake;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Shape_RayCast;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3World_CastMover;
import static org.ngengine.box3d4j.B3.b3World_CastRayClosest;
import static org.ngengine.box3d4j.B3.b3World_CastShape;
import static org.ngengine.box3d4j.B3.b3World_CollideMover;
import static org.ngengine.box3d4j.B3.b3World_OverlapShape;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

/**
 * Direct, native-backed translation of both precision modes in upstream test_large_world.c.
 */
final class LargeWorldParityTest {
    private static final int STACK_COUNT = 6;
    private static final int MAX_STEPS = 400;

    @Test
    void upstreamLargeWorldScenariosMatchNative() throws Exception {
        List<String> output = new ArrayList<>();

        StackResult origin = checkScenarios(output, 0.0f);
        if (B3.b3IsDoublePrecision()) {
            StackResult far = checkScenarios(output, 1.0e7f);
            assertEquals(origin.sleepStep, far.sleepStep);
            for (int i = 0; i < STACK_COUNT; ++i) {
                b3Vec3 a = origin.relativePositions[i];
                b3Vec3 b = far.relativePositions[i];
                assertEquals(a.x, b.x, 1.0e-3f);
                assertEquals(a.y, b.y, 1.0e-3f);
                assertEquals(a.z, b.z, 1.0e-3f);
            }
        }
        assertEquals(runNativeProbe(), String.join("\n", output));
    }

    private static StackResult checkScenarios(List<String> output, float baseX) {
        StackResult stack = runStack(baseX);
        StringBuilder stackLine = new StringBuilder("stack ").append(stack.sleepStep);
        for (b3Vec3 p : stack.relativePositions) {
            stackLine.append(format(" %08x %08x %08x", bits(p.x), bits(p.y), bits(p.z)));
        }
        output.add(stackLine.toString());

        float bullet = runBullet(baseX);
        output.add(format("bullet %08x", bits(bullet)));

        QueryResult query = runQueries(baseX);
        output.add(format("query %d %08x %d %08x %d %d %08x %d %08x",
                query.castHit ? 1 : 0,
                bits(query.castRelX),
                query.overlapHit ? 1 : 0,
                bits(query.moverFraction),
                query.planeCount,
                query.rayHit ? 1 : 0,
                bits(query.rayRelX),
                query.shapeRayHit ? 1 : 0,
                bits(query.shapeRayRelX)));

        assertTrue(stack.sleepStep >= 0);
        assertTrue(bullet < 5.0f);
        assertTrue(query.castHit);
        assertTrue(query.overlapHit);
        assertTrue(query.moverFraction < 1.0f);
        assertTrue(query.planeCount > 0);
        assertTrue(query.rayHit);
        assertTrue(query.shapeRayHit);
        assertEquals(-1.0f, query.castRelX, 0.05f);
        assertEquals(-1.0f, query.rayRelX, 0.05f);
        assertEquals(-1.0f, query.shapeRayRelX, 0.05f);
        return stack;
    }

    private static StackResult runStack(float baseX) {
        b3Pos base = new b3Pos(baseX, 0.0f, 0.0f);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef groundDef = b3DefaultBodyDef();
            groundDef.position = base.copy();
            b3BodyId ground = b3CreateBody(world, groundDef);
            b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(10.0f, 1.0f, 10.0f).base);

            b3BodyId[] bodies = new b3BodyId[STACK_COUNT];
            for (int i = 0; i < STACK_COUNT; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = b3OffsetPos(base, new b3Vec3(0.0f, 2.0f + 1.05f * i, 0.0f));
                bodies[i] = b3CreateBody(world, bodyDef);
                b3ShapeDef shapeDef = b3DefaultShapeDef();
                shapeDef.density = 1.0f;
                b3CreateHullShape(bodies[i], shapeDef, b3MakeCubeHull(0.5f).base);
            }

            StackResult result = new StackResult();
            result.sleepStep = -1;
            for (int step = 0; step < MAX_STEPS; ++step) {
                b3World_Step(world, 1.0f / 60.0f, 4);
                if (result.sleepStep < 0 && !b3Body_IsAwake(bodies[STACK_COUNT - 1])) {
                    result.sleepStep = step;
                }
            }
            for (int i = 0; i < STACK_COUNT; ++i) {
                result.relativePositions[i] = b3SubPos(b3Body_GetPosition(bodies[i]), base);
            }
            return result;
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static float runBullet(float baseX) {
        b3Pos base = new b3Pos(baseX, 0.0f, 0.0f);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef wallDef = b3DefaultBodyDef();
            wallDef.type = b3_staticBody;
            wallDef.position = b3OffsetPos(base, new b3Vec3(5.0f, 0.0f, 0.0f));
            b3BodyId wall = b3CreateBody(world, wallDef);
            b3CreateHullShape(wall, b3DefaultShapeDef(), b3MakeBoxHull(0.05f, 5.0f, 5.0f).base);

            b3BodyDef bulletDef = b3DefaultBodyDef();
            bulletDef.type = b3_dynamicBody;
            bulletDef.isBullet = true;
            bulletDef.gravityScale = 0.0f;
            bulletDef.position = base.copy();
            bulletDef.linearVelocity = new b3Vec3(200.0f, 0.0f, 0.0f);
            b3BodyId bullet = b3CreateBody(world, bulletDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            b3CreateSphereShape(bullet, shapeDef, new b3Sphere(new b3Vec3(), 0.1f));

            for (int step = 0; step < 30; ++step) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            return b3SubPos(b3Body_GetPosition(bullet), base).x;
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static QueryResult runQueries(float baseX) {
        b3Pos base = new b3Pos(baseX, 0.0f, 0.0f);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_staticBody;
            bodyDef.position = base.copy();
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3ShapeId shape = b3CreateHullShape(body, b3DefaultShapeDef(),
                    b3MakeBoxHull(1.0f, 1.0f, 1.0f).base);
            b3World_Step(world, 1.0f / 60.0f, 1);

            QueryResult result = new QueryResult();
            b3ShapeProxy castProxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3(-5.0f, 0.0f, 0.0f) }, 1,
                    0.25f);
            b3World_CastShape(world, base, castProxy, new b3Vec3(10.0f, 0.0f, 0.0f), b3DefaultQueryFilter(),
                    (b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, long materialId,
                            int triangleIndex, int childIndex, Object context) -> {
                        result.castHit = true;
                        result.castRelX = b3SubPos(point, base).x;
                        return fraction;
                    }, null);

            b3ShapeProxy overlapProxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3() }, 1, 0.5f);
            b3World_OverlapShape(world, base, overlapProxy, b3DefaultQueryFilter(),
                    (b3ShapeId shapeId, Object context) -> {
                        result.overlapHit = true;
                        return true;
                    }, null);

            b3Capsule moverCast = new b3Capsule(new b3Vec3(-5.0f, -0.3f, 0.0f), new b3Vec3(-5.0f, 0.3f, 0.0f),
                    0.25f);
            result.moverFraction = b3World_CastMover(world, base, moverCast, new b3Vec3(10.0f, 0.0f, 0.0f),
                    b3DefaultQueryFilter(), null, null);

            b3Capsule moverCollide = new b3Capsule(new b3Vec3(-1.1f, -0.3f, 0.0f),
                    new b3Vec3(-1.1f, 0.3f, 0.0f), 0.3f);
            b3World_CollideMover(world, base, moverCollide, b3DefaultQueryFilter(),
                    (b3ShapeId shapeId, b3PlaneResult[] planes, int count, Object context) -> {
                        result.planeCount += count;
                        return true;
                    }, null);

            b3Pos rayOrigin = b3OffsetPos(base, new b3Vec3(-5.0f, 0.0f, 0.0f));
            b3RayResult ray = b3World_CastRayClosest(world, rayOrigin, new b3Vec3(10.0f, 0.0f, 0.0f),
                    b3DefaultQueryFilter());
            result.rayHit = ray.hit;
            result.rayRelX = ray.hit ? b3SubPos(ray.point, base).x : 0.0f;

            b3WorldCastOutput shapeRay = b3Shape_RayCast(shape, rayOrigin, new b3Vec3(10.0f, 0.0f, 0.0f));
            result.shapeRayHit = shapeRay.hit;
            result.shapeRayRelX = shapeRay.hit ? b3SubPos(shapeRay.point, base).x : 0.0f;
            return result;
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static String runNativeProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_large_world_probe");
        Files.createDirectories(output);
        NativeProbe.compile(root, "box3d_large_world_probe.c", executable);
        Process process = new ProcessBuilder(executable.toString()).directory(root.toFile())
                .redirectErrorStream(true).start();
        String text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), text);
        return text;
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String format(String pattern, Object... values) {
        return String.format(Locale.ROOT, pattern, values);
    }

    private static final class StackResult {
        final b3Vec3[] relativePositions = {
                new b3Vec3(), new b3Vec3(), new b3Vec3(), new b3Vec3(), new b3Vec3(), new b3Vec3()
        };
        int sleepStep;
    }

    private static final class QueryResult {
        boolean castHit;
        float castRelX;
        boolean overlapHit;
        float moverFraction;
        int planeCount;
        boolean rayHit;
        float rayRelX;
        boolean shapeRayHit;
        float shapeRayRelX;
    }
}
