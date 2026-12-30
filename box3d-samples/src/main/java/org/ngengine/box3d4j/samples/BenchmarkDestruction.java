package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultExplosionDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_Explode;
import static org.ngengine.box3d4j.B3.b3_colorAqua;
import static org.ngengine.box3d4j.B3.b3_colorCornsilk;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3ExplosionDef;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct release-size port of Benchmark / Destruction.
 */
public final class BenchmarkDestruction {
    private static final int GRID_COUNT = 20;
    private static final float EXTENT = 2.5f;

    private BenchmarkDestruction() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.capacity.dynamicShapeCount = GRID_COUNT * GRID_COUNT * GRID_COUNT;
        worldDef.capacity.dynamicBodyCount = GRID_COUNT * GRID_COUNT * GRID_COUNT;
        worldDef.capacity.contactCount = 50000;
        if (hooks != null) {
            hooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        State state = new State(world);
        state.create();
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> state.draw(sink);
        return new SampleScene("benchmark-destruction", world, state.focus,
                null, (float timeStep) -> state.afterStep(), List.of(), true, state::close, overlay);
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
        final b3BodyId[] bodyIds = new b3BodyId[GRID_COUNT * GRID_COUNT * GRID_COUNT];
        final b3BodyId focus = new b3BodyId();
        final SampleRandom random = new SampleRandom(12345);
        final b3ExplosionDef explosion = b3DefaultExplosionDef();
        b3MeshData gridMesh;
        int bodyCount;
        int stepCount;

        State(b3WorldId world) {
            this.world = world;
        }

        void create() {
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            gridMesh = b3CreateGridMesh(40, 40, 1.0f, 0, true);
            b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
            b3CreateMeshShape(ground, shapeDef, gridMesh, b3Vec3_one);
            explosion.radius = EXTENT;
            explosion.falloff = 0.5f * EXTENT;
            explosion.position = new b3Pos(0.0f, 2.0f * EXTENT, 0.0f);
            explosion.impulsePerArea = 1000.0f;
            spawn();
        }

        void spawn() {
            float a = EXTENT / GRID_COUNT;
            b3BoxHull box = b3MakeBoxHull(0.8f * a, 0.8f * a, 0.8f * a);
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            bodyCount = 0;
            for (int i = 0; i < GRID_COUNT; ++i) {
                for (int j = 0; j < GRID_COUNT; ++j) {
                    for (int k = 0; k < GRID_COUNT; ++k) {
                        if (random.intRange(1, 2) == 1) {
                            continue;
                        }
                        bodyDef.position = new b3Pos(
                                (2.0f * i - GRID_COUNT + 1.0f) * a,
                                (2.0f * j + 1.0f) * a,
                                (2.0f * k - GRID_COUNT + 1.0f) * a);
                        b3BodyId body = b3CreateBody(world, bodyDef);
                        b3CreateHullShape(body, shapeDef, box.base);
                        bodyIds[bodyCount++] = body;
                        copy(focus, body);
                    }
                }
            }
            b3World_Explode(world, explosion);
        }

        void destroyBodies() {
            for (int i = 0; i < bodyCount; ++i) {
                if (b3Body_IsValid(bodyIds[i])) {
                    b3DestroyBody(bodyIds[i]);
                }
                bodyIds[i] = null;
            }
            bodyCount = 0;
        }

        void afterStep() {
            ++stepCount;
            if (stepCount % 140 == 0) {
                destroyBodies();
                spawn();
            }
        }

        void draw(SampleOverlay.Sink sink) {
            sink.sphere(new b3WorldTransform(explosion.position, b3Quat_identity),
                    new b3Sphere(b3Vec3_zero, explosion.radius), b3_colorAqua);
            sink.sphere(new b3WorldTransform(explosion.position, b3Quat_identity),
                    new b3Sphere(b3Vec3_zero, explosion.radius + explosion.falloff),
                    b3_colorCornsilk);
        }

        void close() {
            b3DestroyMesh(gridMesh);
        }

        private static void copy(b3BodyId target, b3BodyId source) {
            target.index1 = source.index1;
            target.world0 = source.world0;
            target.generation = source.generation;
        }
    }
}
