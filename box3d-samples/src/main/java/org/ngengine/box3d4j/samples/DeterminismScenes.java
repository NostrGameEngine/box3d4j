package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_HASH_INIT;
import static org.ngengine.box3d4j.B3.B3_MAX_WORKERS;
import static org.ngengine.box3d4j.B3.b3Body_GetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateRock;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWave;
import static org.ngengine.box3d4j.B3.b3CreateWaveMesh;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Hash;
import static org.ngengine.box3d4j.B3.b3IsDoublePrecision;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_CastRayClosest;
import static org.ngengine.box3d4j.B3.b3World_CastShape;
import static org.ngengine.box3d4j.B3.b3World_GetAwakeBodyCount;
import static org.ngengine.box3d4j.B3.b3World_OverlapAABB;
import static org.ngengine.box3d4j.B3.b3World_SetGravity;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.List;
import org.ngengine.box3d4j.b3AABB;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3HeightFieldData;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3QueryFilter;
import org.ngengine.box3d4j.b3RayResult;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3ShapeProxy;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Shared Wave Pile, Query Spawn and Mesh Drop scenarios from native determinism.c/stability.c.
 */
public final class DeterminismScenes {
    public enum Scenario {
        WAVE_PILE, QUERY_SPAWN, MESH_DROP
    }

    private DeterminismScenes() {
    }

    static ByteBuffer transformBuffer() {
        return ByteBuffer.allocate(b3IsDoublePrecision() ? 40 : 28).order(ByteOrder.LITTLE_ENDIAN);
    }

    static int hashTransform(int hash, ByteBuffer bytes, b3WorldTransform xf) {
        bytes.clear();
        if (b3IsDoublePrecision()) {
            bytes.putDouble(xf.p.x).putDouble(xf.p.y).putDouble(xf.p.z);
        } else {
            bytes.putFloat((float) xf.p.x).putFloat((float) xf.p.y).putFloat((float) xf.p.z);
        }
        bytes.putFloat(xf.q.v.x).putFloat(xf.q.v.y).putFloat(xf.q.v.z).putFloat(xf.q.s);
        return b3Hash(hash, bytes.array(), bytes.position());
    }

    public static SampleScene createScene(Scenario scenario, WorldDebugHooks hooks) {
        return fixture(scenario, hooks, 0, scenario == Scenario.QUERY_SPAWN ? 10 : 1).scene;
    }

    public static SampleResult run(Scenario scenario, int steps) {
        try (SampleScene scene = createScene(scenario, null)) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    /**
     * Runs the native unit-test cadence, including a query/spawn cycle after every step.
     */
    public static Result runUntilSleep(Scenario scenario, int workers, int limit) {
        if (workers < 1 || workers > B3_MAX_WORKERS || limit < 1) {
            throw new IllegalArgumentException("invalid worker count or step limit");
        }
        Fixture fixture = fixture(scenario, null, workers, 1);
        try (SampleScene scene = fixture.scene) {
            State state = fixture.state;
            while (state.hash == 0 && state.steps < limit) {
                scene.step();
            }
            return new Result(state.hash != 0, state.steps, state.sleepStep, state.hash,
                    state.queryHits, state.queryHash, scene.result());
        }
    }

    private static Fixture fixture(Scenario scenario, WorldDebugHooks hooks, int workers, int cadence) {
        b3WorldDef def = b3DefaultWorldDef();
        if (workers > 0) {
            def.workerCount = workers;
        }
        if (hooks != null) {
            hooks.applyTo(def);
        }
        b3WorldId world = b3CreateWorld(def);
        State state = new State(world, scenario);
        try {
            state.create();
            SampleScene scene = new SampleScene(scenario.name().toLowerCase(java.util.Locale.ROOT)
                    .replace('_', '-'), world, state.focus, null, (float dt) -> {
                        if (state.hash == 0 && state.frames++ % cadence == 0) {
                            state.update();
                        }
                    }, List.of(), true, state::close);
            return new Fixture(scene, state);
        } catch (RuntimeException | Error failure) {
            state.close();
            b3DestroyWorld(world);
            throw failure;
        }
    }

    private static final class State {
        final b3WorldId world;
        final Scenario scenario;
        final b3BodyId focus = new b3BodyId();
        final b3BodyId[] bodies;
        final ByteBuffer bytes = DeterminismScenes.transformBuffer();
        SampleRandom random;
        b3HeightFieldData field;
        b3MeshData mesh;
        int count;
        int steps;
        int sleepStep;
        int hash;
        int queryHits;
        int queryHash;
        int frames;

        State(b3WorldId world, Scenario scenario) {
            this.world = world;
            this.scenario = scenario;
            bodies = new b3BodyId[scenario == Scenario.WAVE_PILE ? 100
                    : scenario == Scenario.QUERY_SPAWN ? 50 : 400];
        }

        void create() {
            if (scenario == Scenario.QUERY_SPAWN) {
                random = new SampleRandom(71689);
                b3World_SetGravity(world, b3Vec3_zero);
                return;
            }
            b3BodyDef groundDef = b3DefaultBodyDef();
            b3ShapeDef shape = b3DefaultShapeDef();
            if (scenario == Scenario.WAVE_PILE) {
                random = new SampleRandom(52977);
                field = b3CreateWave(21, 21, new b3Vec3(1.0f, 0.6f, 1.0f), 0.08f, 0.06f, false);
                groundDef.position = new b3Pos(-10.0f, 0.0f, -10.0f);
                b3CreateHeightFieldShape(b3CreateBody(world, groundDef), shape, field);
                createPile();
            } else {
                random = new SampleRandom((int) 3963634789L);
                mesh = b3CreateWaveMesh(40, 40, 1.0f, 0.5f, 0.1f, 0.2f);
                shape.filter.categoryBits = 1;
                b3CreateMeshShape(b3CreateBody(world, groundDef), shape, mesh, b3Vec3_one);
                b3BodyDef body = b3DefaultBodyDef();
                body.type = b3_dynamicBody;
                shape = b3DefaultShapeDef();
                shape.baseMaterial.rollingResistance = 0.1f;
                shape.filter.categoryBits = 2;
                shape.filter.maskBits = 1;
                b3HullData box = b3MakeBoxHull(0.02f, 0.2f, 0.04f).base;
                for (int i = 0; i < 20; ++i) {
                    for (int j = 0; j < 20; ++j) {
                        body.linearVelocity = random.uniform(-1.0f, 1.0f);
                        body.angularVelocity = random.uniform(-5.0f, 5.0f);
                        body.position = new b3Pos(0.5f * (i - 10), 5.0f, 0.5f * (j - 10));
                        b3CreateHullShape(addBody(body), shape, box);
                    }
                }
            }
        }

        void createPile() {
            b3HullData rock = b3CreateRock(0.55f);
            try {
                b3HullData box = b3MakeBoxHull(0.45f, 0.3f, 0.55f).base;
                b3Sphere sphere = new b3Sphere(b3Vec3_zero, 0.5f);
                b3Capsule capsule = new b3Capsule(new b3Vec3(0, -0.3f, 0),
                        new b3Vec3(0, 0.3f, 0), 0.35f);
                b3BodyDef body = b3DefaultBodyDef();
                body.type = b3_dynamicBody;
                b3ShapeDef shape = b3DefaultShapeDef();
                shape.baseMaterial.rollingResistance = 0.3f;
                for (int layer = 0; layer < 4; ++layer) {
                    for (int i = 0; i < 5; ++i) {
                        for (int j = 0; j < 5; ++j) {
                            b3Vec3 jitter = random.uniform(-0.3f, 0.3f);
                            body.position = new b3Pos(1.7f * (i - 2.0f) + jitter.x,
                                    2.5f + 1.6f * layer + 0.3f * jitter.y,
                                    1.7f * (j - 2.0f) + jitter.z);
                            body.rotation = random.quaternion();
                            int type = count % 4;
                            b3BodyId id = addBody(body);
                            if (type == 0) {
                                b3CreateSphereShape(id, shape, sphere);
                            } else if (type == 1) {
                                b3CreateCapsuleShape(id, shape, capsule);
                            } else {
                                b3CreateHullShape(id, shape, type == 2 ? box : rock);
                            }
                        }
                    }
                }
            } finally {
                b3DestroyHull(rock);
            }
        }

        b3BodyId addBody(b3BodyDef def) {
            b3BodyId id = b3CreateBody(world, def);
            if (count == 0) {
                focus.index1 = id.index1;
                focus.world0 = id.world0;
                focus.generation = id.generation;
            }
            bodies[count++] = id;
            return id;
        }

        void update() {
            if (scenario == Scenario.QUERY_SPAWN && count < bodies.length) {
                spawn();
            } else if (hash == 0 && b3World_GetAwakeBodyCount(world) == 0) {
                hash = B3_HASH_INIT;
                for (b3BodyId body : bodies) {
                    b3WorldTransform xf = b3Body_GetTransform(body);
                    hash = DeterminismScenes.hashTransform(hash, bytes, xf);
                }
                sleepStep = steps;
            }
            ++steps;
        }

        void spawn() {
            b3QueryFilter filter = b3DefaultQueryFilter();
            b3Vec3 origin = random.uniform(-12.0f, 12.0f);
            b3Pos rayOrigin = new b3Pos(origin.x, origin.y, origin.z);
            b3Vec3 translation = b3MulSV(30.0f, random.unitVector());
            b3RayResult ray = b3World_CastRayClosest(world, rayOrigin, translation, filter);
            b3Pos position;
            if (ray.hit) {
                ++queryHits;
                hashQueryFloat(ray.fraction);
                bytes.clear();
                bytes.putFloat(ray.normal.x).putFloat(ray.normal.y).putFloat(ray.normal.z);
                queryHash = b3Hash(queryHash, bytes.array(), 12);
                position = b3OffsetPos(ray.point, b3MulSV(1.2f, ray.normal));
            } else {
                b3Vec3 p = random.uniform(-6.0f, 6.0f);
                position = new b3Pos(p.x, p.y, p.z);
            }
            b3Vec3 center = random.uniform(-10.0f, 10.0f);
            float extent = random.range(1.0f, 4.0f);
            int[] overlap = { 0 };
            b3World_OverlapAABB(world, new b3AABB(
                    new b3Vec3(center.x - extent, center.y - extent, center.z - extent),
                    new b3Vec3(center.x + extent, center.y + extent, center.z + extent)), filter,
                    (b3ShapeId id, Object context) -> {
                        ++overlap[0];
                        ++queryHits;
                        bytes.clear();
                        bytes.putInt(id.index1);
                        queryHash = b3Hash(queryHash, bytes.array(), 4);
                        return true;
                    }, null);
            float[] fraction = { 1.0f };
            b3ShapeProxy proxy = new b3ShapeProxy(new b3Vec3[] { b3Vec3_zero }, 1, 0.5f);
            b3World_CastShape(world, rayOrigin, proxy, translation, filter,
                    (b3ShapeId id, b3Pos point, b3Vec3 normal, float f, long material, int triangle,
                            int child, Object context) -> {
                        fraction[0] = f;
                        return f;
                    }, null);
            if (fraction[0] < 1.0f) {
                ++queryHits;
                hashQueryFloat(fraction[0]);
            }
            float size = 0.3f + 0.2f * fraction[0];
            b3BodyDef body = b3DefaultBodyDef();
            body.type = b3_dynamicBody;
            body.position = position;
            body.rotation = random.quaternion();
            body.linearVelocity = random.uniform(-0.2f, 0.2f);
            body.angularVelocity = random.uniform(-0.5f, 0.5f);
            body.linearDamping = 1.0f;
            body.angularDamping = 1.0f;
            int type = (count + overlap[0]) % 3;
            b3BodyId id = addBody(body);
            b3ShapeDef shape = b3DefaultShapeDef();
            shape.baseMaterial.rollingResistance = 0.2f;
            if (type == 0) {
                b3CreateSphereShape(id, shape, new b3Sphere(b3Vec3_zero, size));
            } else if (type == 1) {
                b3CreateCapsuleShape(id, shape, new b3Capsule(
                        new b3Vec3(0, -size, 0), new b3Vec3(0, size, 0), 0.7f * size));
            } else {
                b3CreateHullShape(id, shape, b3MakeBoxHull(size, 0.7f * size, 0.5f * size).base);
            }
        }

        void hashQueryFloat(float value) {
            bytes.clear();
            bytes.putFloat(value);
            queryHash = b3Hash(queryHash, bytes.array(), 4);
        }

        void close() {
            if (field != null) {
                b3DestroyHeightField(field);
            }
            if (mesh != null) {
                b3DestroyMesh(mesh);
            }
        }
    }

    public static final class Result {
        public final boolean done;
        public final int steps;
        public final int sleepStep;
        public final int hash;
        public final int queryHitCount;
        public final int queryHash;
        public final SampleResult sample;

        Result(boolean done, int steps, int sleepStep, int hash, int queryHitCount,
                int queryHash, SampleResult sample) {
            this.done = done;
            this.steps = steps;
            this.sleepStep = sleepStep;
            this.hash = hash;
            this.queryHitCount = queryHitCount;
            this.queryHash = queryHash;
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
