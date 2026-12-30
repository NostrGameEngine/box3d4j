package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_SetTargetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRock;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct release-size port of Benchmark / Junkyard.
 */
public final class BenchmarkJunkyard {
    private BenchmarkJunkyard() {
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
        State state = new State(world);
        state.create();
        return new SampleScene("benchmark-junkyard", world, state.pusher,
                state::beforeStep, null, List.of());
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static final class State {
        final b3WorldId world;
        final b3BodyId pusher = new b3BodyId();
        final float radius = 35.0f;
        float degrees;

        State(b3WorldId world) {
            this.world = world;
        }

        void create() {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position.y = -1.0f;
            b3BodyId ground = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3CreateHullShape(ground, shapeDef,
                    b3MakeBoxHull(120.0f, 1.0f, 120.0f).base);
            b3CreateHullShape(ground, shapeDef, b3MakeOffsetBoxHull(
                    1.0f, 8.0f, 50.0f, new b3Vec3(-50.0f, 8.0f, 0.0f)).base);
            b3CreateHullShape(ground, shapeDef, b3MakeOffsetBoxHull(
                    1.0f, 8.0f, 50.0f, new b3Vec3(50.0f, 8.0f, 0.0f)).base);
            b3CreateHullShape(ground, shapeDef, b3MakeOffsetBoxHull(
                    50.0f, 8.0f, 1.0f, new b3Vec3(0.0f, 8.0f, -50.0f)).base);
            b3CreateHullShape(ground, shapeDef, b3MakeOffsetBoxHull(
                    50.0f, 8.0f, 1.0f, new b3Vec3(0.0f, 8.0f, 50.0f)).base);

            b3HullData rock = b3CreateRock(1.5f);
            bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            shapeDef = b3DefaultShapeDef();
            for (int y = 0; y < 24; ++y) {
                for (int x = 0; x <= 20; ++x) {
                    for (int z = 0; z <= 20; ++z) {
                        bodyDef.position = new b3Pos(-40.0f + 4.0f * x,
                                4.0f * y + 25.0f, -40.0f + 4.0f * z);
                        b3BodyId body = b3CreateBody(world, bodyDef);
                        b3CreateHullShape(body, shapeDef, rock);
                    }
                }
            }
            b3DestroyHull(rock);

            b3HullData cylinder = b3CreateCylinder(24.0f, 4.0f, 0.0f, 16);
            bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_kinematicBody;
            bodyDef.position = new b3Pos(radius, 0.0f, 0.0f);
            copy(pusher, b3CreateBody(world, bodyDef));
            b3CreateHullShape(pusher, b3DefaultShapeDef(), cylinder);
            b3DestroyHull(cylinder);
        }

        void beforeStep(float timeStep) {
            degrees += -6.0f * timeStep;
            float radians = degrees * B3_PI / 180.0f;
            b3Pos target = new b3Pos(radius * (float) StrictMath.cos(radians),
                    0.0f, radius * (float) StrictMath.sin(radians));
            b3Body_SetTargetTransform(pusher,
                    new b3WorldTransform(target, b3Quat_identity), timeStep, false);
        }

        private static void copy(b3BodyId target, b3BodyId source) {
            target.index1 = source.index1;
            target.world0 = source.world0;
            target.generation = source.generation;
        }
    }
}
