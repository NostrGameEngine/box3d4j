package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct release-size port of Benchmark / Convex Pile.
 */
public final class BenchmarkConvexPile {
    public static final int COUNT_X = 8;
    public static final int COUNT_Z = 8;
    public static final int LAYERS = 80;
    public static final int POINT_COUNT = 32;

    private BenchmarkConvexPile() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(0, -1, 0);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(250, 1, 250).base);

        Random random = new Random(42);
        b3Vec3[] points = new b3Vec3[POINT_COUNT];
        for (int i = 0; i < points.length; ++i) {
            points[i] = b3MulSV(2.0f, random.unitPoint());
        }
        b3HullData convex = b3CreateHull(points, POINT_COUNT, POINT_COUNT);
        bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BodyId focus = new b3BodyId();
        for (int layer = 0; layer < LAYERS; ++layer) {
            for (int z = 0; z < COUNT_Z; ++z) {
                for (int x = 0; x < COUNT_X; ++x) {
                    bodyDef.position = new b3Pos((x - 0.5f * COUNT_X) * 4.0f,
                            2.0f + 4.0f * layer, (z - 0.5f * COUNT_Z) * 4.0f);
                    b3BodyId body = b3CreateBody(world, bodyDef);
                    if (!b3Body_IsValid(focus)) {
                        copy(focus, body);
                    }
                    b3CreateHullShape(body, shapeDef, convex);
                }
            }
        }
        b3DestroyHull(convex);
        return new SampleScene("benchmark-convex-pile", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void copy(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }

    private static final class Random {
        int state;

        Random(int seed) {
            state = seed;
        }

        int next() {
            state = state * 2147001325 + 715136305;
            return state;
        }

        float scalar() {
            return (next() & 0xffff) / 65535.0f - 0.5f;
        }

        b3Vec3 unitPoint() {
            b3Vec3 point;
            do {
                point = new b3Vec3(scalar(), scalar(), scalar());
            } while (b3Dot(point, point) > 0.25f);
            return b3Normalize(point);
        }
    }
}
