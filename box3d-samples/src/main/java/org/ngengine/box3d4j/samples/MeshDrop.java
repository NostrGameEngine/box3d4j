package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenterOfMass;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWaveMesh;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3GetTicks;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_GetBodyEvents;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup and control port of Continuous / Mesh Drop from {@code sample_continuous.cpp}.
 */
public final class MeshDrop {
    private static final int GRID_COUNT = 32;
    private static final int BODY_COUNT = GRID_COUNT * GRID_COUNT;

    private MeshDrop() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        return createScene(debugHooks, (int) b3GetTicks(), false);
    }

    /**
     * Deterministic setup entry used by the native sample oracle.
     */
    public static SampleScene createScene(WorldDebugHooks debugHooks, int seed) {
        return createScene(debugHooks, seed, true);
    }

    static SampleScene createScene(WorldDebugHooks debugHooks, int seed, boolean fixedSeed) {
        return createScene(debugHooks, seed, fixedSeed, false);
    }

    static SampleScene rough(WorldDebugHooks hooks) {
        return createScene(hooks, (int) b3GetTicks(), false, true);
    }

    private static SampleScene createScene(WorldDebugHooks debugHooks, int seed, boolean fixedSeed,
            boolean rough) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) {
            debugHooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        State state = new State(seed, fixedSeed, rough);
        state.cylinder = b3CreateCylinder(0.4f, 0.05f, 0.0f, 6);
        createGround(world, state);
        generate(world, state);

        SampleControl type = SampleControl.choice("type", "Type",
                new String[] { "box", "capsule", "cylinder", "sphere" }, () -> state.shapeType,
                (int value) -> {
                    state.shapeType = value;
                    state.stepCount = 0;
                    generate(world, state);
                });
        SampleControl amplitude = SampleControl.decimal("amplitude", "Amplitude",
                () -> state.groundAmplitude, (Float value) -> {
                    state.groundAmplitude = value;
                    createGround(world, state);
                    generate(world, state);
                }, 0.0f, rough ? 0.05f : 1.0f, rough ? 0.005f : 0.1f, rough ? 3 : 1);
        SampleControl regenerate = SampleControl.action("generate", "Generate",
                () -> generate(world, state));
        SampleControl auto = SampleControl.toggle("auto-generate", "Auto Generate",
                () -> state.autoGenerate, (Boolean value) -> {
                    state.autoGenerate = value;
                    state.stepCount = 0;
                });

        SampleScene.StepHook afterStep = (float timeStep) -> afterStep(world, state, timeStep);
        return new SampleScene(rough ? "rough-mesh-drop" : "mesh-drop", world, state.focus, null, afterStep,
                List.of(type, amplitude, regenerate, auto));
    }

    private static void createGround(b3WorldId world, State state) {
        if (b3Body_IsValid(state.ground)) {
            b3DestroyBody(state.ground);
        }
        b3BodyDef bodyDef = b3DefaultBodyDef();
        state.ground = b3CreateBody(world, bodyDef);

        b3MeshData mesh = state.rough
                ? b3CreateWaveMesh(640, 640, 0.03125f, state.groundAmplitude, 4.7f, 5.9f)
                : b3CreateWaveMesh(40, 40, 1.0f, state.groundAmplitude, 0.1f, 0.2f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.filter.categoryBits = 1;
        b3CreateMeshShape(state.ground, shapeDef, mesh, b3Vec3_one);
        b3DestroyMesh(mesh);

        float extent = state.rough ? 10.0f : 20.0f;
        addWall(state.ground, shapeDef, new b3Vec3(0.0f, 1.0f, -extent),
                extent, 1.0f, 0.1f);
        addWall(state.ground, shapeDef, new b3Vec3(0.0f, 1.0f, extent),
                extent, 1.0f, 0.1f);
        addWall(state.ground, shapeDef, new b3Vec3(-extent, 1.0f, 0.0f),
                0.1f, 1.0f, extent);
        addWall(state.ground, shapeDef, new b3Vec3(extent, 1.0f, 0.0f),
                0.1f, 1.0f, extent);
    }

    private static void addWall(b3BodyId body, b3ShapeDef shapeDef, b3Vec3 center,
            float x, float y, float z) {
        b3Transform transform = new b3Transform(center, b3Quat_identity);
        b3CreateHullShape(body, shapeDef, b3MakeTransformedBoxHull(x, y, z, transform).base);
    }

    private static void generate(b3WorldId world, State state) {
        for (int i = 0; i < state.bodies.length; ++i) {
            if (b3Body_IsValid(state.bodies[i])) {
                b3DestroyBody(state.bodies[i]);
            }
            state.bodies[i] = null;
        }

        b3HullData box = b3MakeBoxHull(0.02f, 0.2f, 0.04f).base;
        b3Capsule capsule = new b3Capsule(new b3Vec3(0.0f, -0.2f, 0.0f),
                new b3Vec3(0.0f, 0.2f, 0.0f), 0.05f);
        b3Sphere sphere = new b3Sphere(b3Vec3_zero, 0.05f);
        int seed = state.fixedSeed ? state.seed : (int) b3GetTicks();
        SampleRandom random = new SampleRandom(seed);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.rollingResistance = state.shapeType == 1 ? 0.4f : 0.1f;
        shapeDef.filter.categoryBits = 2;
        shapeDef.filter.maskBits = 1;

        int bodyIndex = 0;
        for (int i = 0; i < GRID_COUNT; ++i) {
            for (int j = 0; j < GRID_COUNT; ++j) {
                bodyDef.position = new b3Pos(0.5f * (i - 0.5f * GRID_COUNT), 5.0f,
                        0.5f * (j - 0.5f * GRID_COUNT));
                bodyDef.linearVelocity = random.uniform(-1.0f, 1.0f);
                bodyDef.angularVelocity = random.uniform(-5.0f, 5.0f);
                bodyDef.userData = new IndexPair(i, j);
                b3BodyId body = b3CreateBody(world, bodyDef);
                if (state.shapeType == 0) {
                    b3CreateHullShape(body, shapeDef, box);
                } else if (state.shapeType == 1) {
                    b3CreateCapsuleShape(body, shapeDef, capsule);
                } else if (state.shapeType == 2) {
                    b3CreateHullShape(body, shapeDef, state.cylinder);
                } else {
                    b3CreateSphereShape(body, shapeDef, sphere);
                }
                state.bodies[bodyIndex++] = body;
            }
        }
        copyId(state.focus, state.bodies[0]);
        ++state.runCount;
        state.stepCount = 0;
        state.failure = false;
    }

    private static void afterStep(b3WorldId world, State state, float timeStep) {
        ++state.stepCount;
        if (!state.failure) {
            for (b3BodyId body : state.bodies) {
                if (b3Body_IsValid(body) && b3Body_GetWorldCenterOfMass(body).y < -2.0f) {
                    state.failure = true;
                    state.autoGenerate = false;
                    break;
                }
            }
        }
        if (!state.autoGenerate) {
            return;
        }
        if (b3World_GetBodyEvents(world).moveCount == 0) {
            generate(world, state);
        }
        if (timeStep > 0.0f) {
            for (int i = 0; i < 20; ++i) {
                b3World_Step(world, timeStep, 4);
            }
            state.stepCount += 20;
        }
        int maxSteps = state.shapeType == 1 ? 3000 : 1000;
        if (state.stepCount > maxSteps) {
            state.failure = true;
            state.autoGenerate = false;
        }
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void copyId(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }

    private static final class State {
        final b3BodyId[] bodies = new b3BodyId[BODY_COUNT];
        final b3BodyId focus = new b3BodyId();
        final int seed;
        final boolean fixedSeed;
        b3BodyId ground = new b3BodyId();
        b3HullData cylinder;
        float groundAmplitude;
        int shapeType;
        int runCount;
        int stepCount;
        boolean failure;
        boolean autoGenerate;

        private final boolean rough;

        State(int seed, boolean fixedSeed, boolean rough) {
            this.rough = rough;
            groundAmplitude = rough ? 0.015f : 0.5f;
            this.seed = seed;
            this.fixedSeed = fixedSeed;
        }
    }

    private static final class IndexPair {
        final int index1;
        final int index2;

        IndexPair(int index1, int index2) {
            this.index1 = index1;
            this.index2 = index2;
        }
    }
}
