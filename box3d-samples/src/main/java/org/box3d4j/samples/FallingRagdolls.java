package org.box3d4j.samples;

import static org.box3d4j.B3.B3_HASH_INIT;
import static org.box3d4j.B3.B3_MAX_WORKERS;
import static org.box3d4j.B3.b3Body_GetTransform;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateGridMesh;
import static org.box3d4j.B3.b3CreateMeshShape;
import static org.box3d4j.B3.b3CreateTorusMesh;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyMesh;
import static org.box3d4j.B3.b3Hash;
import static org.box3d4j.B3.b3Vec3_one;
import static org.box3d4j.B3.b3World_GetAwakeBodyCount;
import static org.box3d4j.B3.b3World_GetBodyEvents;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.List;
import org.box3d4j.b3BodyDef;
import org.box3d4j.b3BodyId;
import org.box3d4j.b3MeshData;
import org.box3d4j.b3Pos;
import org.box3d4j.b3ShapeDef;
import org.box3d4j.b3WorldDef;
import org.box3d4j.b3WorldId;
import org.box3d4j.b3WorldTransform;

/**
 * Direct port of Determinism / Falling Ragdolls and shared/determinism.c.
 */
public final class FallingRagdolls {
    private static final int RAGDOLL_GROUP_SIZE = 2;
    private static final int RAGDOLL_GRID_COUNT = 2;
    private static final float GRID_SIZE = 15.0f;

    private FallingRagdolls() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        return createFixture(debugHooks, 0).scene;
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    /**
     * Runs the determinism fixture until all bodies sleep or the supplied limit is reached.
     */
    public static Result runUntilSleep(int workerCount, int maxSteps) {
        if (workerCount < 1 || workerCount > B3_MAX_WORKERS) {
            throw new IllegalArgumentException("workerCount must be in [1, 64]");
        }
        if (maxSteps < 1) {
            throw new IllegalArgumentException("maxSteps must be positive");
        }
        Fixture fixture = createFixture(null, workerCount);
        try (SampleScene scene = fixture.scene) {
            while (!fixture.state.done && fixture.state.stepCount < maxSteps) {
                scene.step();
            }
            return new Result(fixture.state.done, fixture.state.stepCount,
                    fixture.state.sleepStep, fixture.state.hash, scene.result());
        }
    }

    private static Fixture createFixture(WorldDebugHooks debugHooks, int workerCount) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (workerCount > 0) {
            worldDef.workerCount = workerCount;
        }
        if (debugHooks != null) {
            debugHooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        State state = new State(world);
        state.create();
        SampleScene.StepHook afterStep = (float timeStep) -> state.update();
        SampleScene scene = new SampleScene("falling-ragdolls", world,
                state.groups[0][0].pelvis(), null, afterStep, List.of(), true,
                state::close);
        return new Fixture(scene, state);
    }

    private static final class State {
        final b3WorldId world;
        final Human[][] groups = new Human[RAGDOLL_GRID_COUNT * RAGDOLL_GRID_COUNT][RAGDOLL_GROUP_SIZE];
        b3MeshData gridMesh;
        b3MeshData torusMesh;
        int stepCount;
        int sleepStep;
        int hash;
        boolean done;

        State(b3WorldId world) {
            this.world = world;
        }

        void create() {
            int halfMeshGridRows = 4;
            float meshGridCellWidth = GRID_SIZE / (2.0f * halfMeshGridRows);
            gridMesh = b3CreateGridMesh(2 * halfMeshGridRows, 2 * halfMeshGridRows,
                    meshGridCellWidth, 0, true);
            torusMesh = b3CreateTorusMesh(16, 16, 0.25f * GRID_SIZE, 1.0f);

            float span = GRID_SIZE * RAGDOLL_GRID_COUNT;
            b3BodyDef bodyDef = b3DefaultBodyDef();
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            bodyDef.position.x = -0.5f * span + 0.5f * GRID_SIZE;
            for (int i = 0; i < RAGDOLL_GRID_COUNT; ++i) {
                bodyDef.position.z = -0.5f * span + 0.5f * GRID_SIZE;
                for (int j = 0; j < RAGDOLL_GRID_COUNT; ++j) {
                    b3BodyId body = b3CreateBody(world, bodyDef);
                    b3CreateMeshShape(body, shapeDef, gridMesh, b3Vec3_one);
                    b3CreateMeshShape(body, shapeDef, torusMesh, b3Vec3_one);
                    createGroup(i, j);
                    bodyDef.position.z += GRID_SIZE;
                }
                bodyDef.position.x += GRID_SIZE;
            }
        }

        private void createGroup(int rowIndex, int columnIndex) {
            int groupIndex = rowIndex * RAGDOLL_GRID_COUNT + columnIndex;
            float span = RAGDOLL_GRID_COUNT * GRID_SIZE;
            float groupDistance = span / RAGDOLL_GRID_COUNT;
            b3Pos position = new b3Pos(
                    -0.5f * span + groupDistance * (columnIndex + 0.5f),
                    15.0f,
                    -0.5f * span + groupDistance * (rowIndex + 0.5f));
            for (int i = 0; i < RAGDOLL_GROUP_SIZE; ++i) {
                Human human = new Human();
                groups[groupIndex][i] = human;
                human.create(world, position, 5.0f, 1.0f, 0.7f,
                        groupIndex, null, false);
                position.x += 0.75f;
            }
        }

        void update() {
            if (hash == 0 && b3World_GetBodyEvents(world).moveCount == 0) {
                if (b3World_GetAwakeBodyCount(world) != 0) {
                    throw new IllegalStateException("zero move events with awake bodies");
                }
                hash = B3_HASH_INIT;
                ByteBuffer bytes = ByteBuffer.allocate(28).order(ByteOrder.LITTLE_ENDIAN);
                for (int i = 0; i < RAGDOLL_GRID_COUNT; ++i) {
                    for (int j = 0; j < RAGDOLL_GRID_COUNT; ++j) {
                        int groupIndex = i * RAGDOLL_GRID_COUNT + j;
                        for (int k = 0; k < RAGDOLL_GROUP_SIZE; ++k) {
                            Human human = groups[groupIndex][k];
                            for (int b = 0; b < Human.BONE_COUNT; ++b) {
                                b3WorldTransform transform = b3Body_GetTransform(
                                        human.bones[b].bodyId);
                                bytes.clear();
                                bytes.putFloat(transform.p.x).putFloat(transform.p.y)
                                        .putFloat(transform.p.z).putFloat(transform.q.v.x)
                                        .putFloat(transform.q.v.y).putFloat(transform.q.v.z)
                                        .putFloat(transform.q.s);
                                hash = b3Hash(hash, bytes.array(), 28);
                            }
                        }
                    }
                }
                sleepStep = stepCount;
            }
            ++stepCount;
            done = hash != 0;
        }

        void close() {
            b3DestroyMesh(gridMesh);
            b3DestroyMesh(torusMesh);
        }
    }

    public static final class Result {
        public final boolean done;
        public final int stepCount;
        public final int sleepStep;
        public final int hash;
        public final SampleResult sample;

        Result(boolean done, int stepCount, int sleepStep, int hash,
                SampleResult sample) {
            this.done = done;
            this.stepCount = stepCount;
            this.sleepStep = sleepStep;
            this.hash = hash;
            this.sample = sample;
        }
    }

    private static final class Fixture {
        final SampleScene scene;
        final State state;

        Fixture(SampleScene scene, State state) {
            this.scene = scene;
            this.state = state;
        }
    }
}
