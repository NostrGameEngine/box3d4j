package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_ApplyMassFromShapes;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenterOfMass;
import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateTorusMesh;
import static org.ngengine.box3d4j.B3.b3CreateWaveMesh;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3InvRotateVector;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct release-size ports of the shared Rain, Trees, and Washer benchmarks.
 */
final class BenchmarkWorldSupport {
    enum Kind {
        RAIN, FALLING_TREES, WASHER
    }

    private BenchmarkWorldSupport() {
    }

    static SampleScene createScene(Kind kind, WorldDebugHooks hooks) {
        switch (kind) {
            case RAIN:
                return rain(hooks);
            case FALLING_TREES:
                return fallingTrees(hooks);
            case WASHER:
                return washer(hooks);
            default:
                throw new IllegalArgumentException("unsupported benchmark " + kind);
        }
    }

    static SampleResult run(Kind kind, int steps) {
        try (SampleScene scene = createScene(kind, null)) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static b3WorldId createWorld(WorldDebugHooks hooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(worldDef);
        }
        return b3CreateWorld(worldDef);
    }

    private static SampleScene rain(WorldDebugHooks hooks) {
        b3WorldId world = createWorld(hooks);
        RainState state = new RainState(world);
        state.create();
        return new SampleScene("benchmark-rain", world, state.focus,
                (float timeStep) -> state.update(), null, List.of(), true, state::close,
                SampleOverlaySupport.axes(
                        new b3WorldTransform(new b3Pos(0.0f, 0.1f, 0.0f), b3Quat_identity), 2.0f));
    }

    private static SampleScene fallingTrees(WorldDebugHooks hooks) {
        b3WorldId world = createWorld(hooks);
        TreeState state = new TreeState(world, hooks);
        state.create(1);
        List<SampleControl> controls = List.of(
                SampleControl.choice("grid-size", "Grid size",
                        new String[] { "100cm", "50cm", "25cm" },
                        () -> state.gridIndex,
                        (int value) -> state.rebuild(value == 0 ? 1 : value == 1 ? 2 : 4, value)));
        return new SampleScene("benchmark-falling-trees", world, state.focus,
                null, null, controls, true, state::close);
    }

    private static SampleScene washer(WorldDebugHooks hooks) {
        b3WorldId world = createWorld(hooks);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position.y = -1.0f;
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(),
                b3MakeBoxHull(60.0f, 1.0f, 60.0f).base);

        bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(0.0f, 21.0f, 0.0f);
        bodyDef.type = b3_kinematicBody;
        bodyDef.angularVelocity = new b3Vec3(0.0f, 0.0f,
                B3_DEG_TO_RAD * 25.0f);
        bodyDef.linearVelocity = new b3Vec3(0.001f, -0.002f, 0.0f);
        b3BodyId washer = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        float r0 = 14.0f;
        float r1 = 16.0f;
        float r2 = 18.0f;
        b3Vec3 negativeDepth = new b3Vec3(0.0f, 0.0f, -10.0f);
        b3Vec3 positiveDepth = new b3Vec3(0.0f, 0.0f, 10.0f);
        float angle = B3_PI / 18.0f;
        b3Quat rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, angle);
        b3Quat offsetRotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.1f * angle);
        b3Vec3 u1 = b3Vec3_axisX.copy();
        for (int i = 0; i < 36; ++i) {
            b3Vec3 u2 = i == 35 ? b3Vec3_axisX.copy() : b3RotateVector(rotation, u1);
            b3Vec3 a1 = b3InvRotateVector(offsetRotation, u1);
            b3Vec3 a2 = b3RotateVector(offsetRotation, u2);
            createWasherSection(washer, shapeDef, negativeDepth, positiveDepth,
                    r1, r2, a1, a2);
            if (i % 9 == 0) {
                createWasherSection(washer, shapeDef, negativeDepth, positiveDepth,
                        r0, r1, u1, u2);
            }
            u1 = u2;
        }

        int gridCount = 20;
        float a = 0.2f;
        b3BoxHull cube = b3MakeBoxHull(a, a, a);
        bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        shapeDef = b3DefaultShapeDef();
        b3BodyId focus = new b3BodyId();
        float x = -2.0f * a * gridCount;
        for (int i = 0; i < gridCount; ++i) {
            float y = -2.0f * a * gridCount + 21.0f;
            for (int j = 0; j < gridCount; ++j) {
                float z = -2.0f * a * gridCount;
                for (int k = 0; k < gridCount; ++k) {
                    bodyDef.position = new b3Pos(x, y, z);
                    b3BodyId body = b3CreateBody(world, bodyDef);
                    b3CreateHullShape(body, shapeDef, cube.base);
                    focus = body;
                    z += 4.0f * a;
                }
                y += 4.0f * a;
            }
            x += 4.0f * a;
        }
        return new SampleScene("benchmark-washer", world, focus);
    }

    private static void createWasherSection(b3BodyId body, b3ShapeDef shapeDef,
            b3Vec3 negativeDepth, b3Vec3 positiveDepth,
            float innerRadius, float outerRadius,
            b3Vec3 a1, b3Vec3 a2) {
        b3Vec3[] points = {
                b3MulAdd(negativeDepth, innerRadius, a1),
                b3MulAdd(negativeDepth, outerRadius, a1),
                b3MulAdd(negativeDepth, innerRadius, a2),
                b3MulAdd(negativeDepth, outerRadius, a2),
                b3MulAdd(positiveDepth, innerRadius, a1),
                b3MulAdd(positiveDepth, outerRadius, a1),
                b3MulAdd(positiveDepth, innerRadius, a2),
                b3MulAdd(positiveDepth, outerRadius, a2)
        };
        b3HullData hull = b3CreateHull(points, points.length, points.length);
        b3CreateHullShape(body, shapeDef, hull);
        b3DestroyHull(hull);
    }

    private static final class RainState {
        static final int GRID_COUNT = 10;
        static final int GROUP_SIZE = 3;
        static final float GRID_SIZE = 15.0f;
        final b3WorldId world;
        final Human[][] groups = new Human[GRID_COUNT * GRID_COUNT][GROUP_SIZE];
        final b3BodyId focus = new b3BodyId();
        b3MeshData gridMesh;
        b3MeshData torusMesh;
        int columnCount;
        int columnIndex;
        int stepCount;

        RainState(b3WorldId world) {
            this.world = world;
        }

        void create() {
            int halfRows = 4;
            float cellWidth = GRID_SIZE / (2.0f * halfRows);
            gridMesh = b3CreateGridMesh(2 * halfRows, 2 * halfRows, cellWidth, 1, true);
            torusMesh = b3CreateTorusMesh(16, 16, 0.25f * GRID_SIZE, 1.0f);
            float span = GRID_SIZE * GRID_COUNT;
            b3BodyDef bodyDef = b3DefaultBodyDef();
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            bodyDef.position.x = -0.5f * span + 0.5f * GRID_SIZE;
            for (int i = 0; i < GRID_COUNT; ++i) {
                bodyDef.position.z = -0.5f * span + 0.5f * GRID_SIZE;
                for (int j = 0; j < GRID_COUNT; ++j) {
                    b3BodyId body = b3CreateBody(world, bodyDef);
                    b3CreateMeshShape(body, shapeDef, gridMesh, b3Vec3_one);
                    b3CreateMeshShape(body, shapeDef, torusMesh, b3Vec3_one);
                    copy(focus, body);
                    bodyDef.position.z += GRID_SIZE;
                }
                bodyDef.position.x += GRID_SIZE;
            }
        }

        void update() {
            int delay = 0x2F;
            if ((stepCount & delay) == 0) {
                if (columnCount < GRID_COUNT) {
                    for (int i = 0; i < GRID_COUNT; ++i) {
                        createGroup(i, columnCount);
                    }
                    columnCount = Math.min(columnCount + 1, GRID_COUNT);
                } else {
                    for (int i = 0; i < GRID_COUNT; ++i) {
                        destroyGroup(i, columnIndex);
                        createGroup(i, columnIndex);
                    }
                    columnIndex = (columnIndex + 1) % GRID_COUNT;
                }
            }
            ++stepCount;
        }

        void createGroup(int row, int column) {
            int groupIndex = row * GRID_COUNT + column;
            float span = GRID_COUNT * GRID_SIZE;
            float distance = span / GRID_COUNT;
            b3Pos position = new b3Pos(-0.5f * span + distance * (column + 0.5f),
                    20.0f, -0.5f * span + distance * (row + 0.5f));
            for (int i = 0; i < GROUP_SIZE; ++i) {
                Human human = new Human();
                groups[groupIndex][i] = human;
                human.create(world, position, 5.0f, 1.0f, 0.7f,
                        groupIndex, null, false);
                position.x += 0.75f;
            }
        }

        void destroyGroup(int row, int column) {
            int groupIndex = row * GRID_COUNT + column;
            for (int i = 0; i < GROUP_SIZE; ++i) {
                if (groups[groupIndex][i] != null) {
                    groups[groupIndex][i].destroy();
                }
                groups[groupIndex][i] = null;
            }
        }

        void close() {
            b3DestroyMesh(gridMesh);
            b3DestroyMesh(torusMesh);
        }
    }

    private static final class TreeState {
        final b3WorldId world;
        final WorldDebugHooks hooks;
        final b3BodyId focus = new b3BodyId();
        b3MeshData mesh;
        int gridIndex;

        TreeState(b3WorldId world, WorldDebugHooks hooks) {
            this.world = world;
            this.hooks = hooks;
        }

        void rebuild(int scale, int index) {
            b3DestroyWorld(world);
            if (mesh != null) {
                b3DestroyMesh(mesh);
            }
            b3WorldDef worldDef = b3DefaultWorldDef();
            if (hooks != null) {
                hooks.applyTo(worldDef);
            }
            copy(world, b3CreateWorld(worldDef));
            gridIndex = index;
            create(scale);
        }

        void create(int scale) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 0.0f);
            b3BodyId ground = b3CreateBody(world, bodyDef);
            mesh = b3CreateWaveMesh(scale * 150, scale * 200, 1.0f / scale,
                    0.4f, 0.05f, 0.1f);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3CreateMeshShape(ground, shapeDef, mesh, b3Vec3_one);
            bodyDef.type = b3_dynamicBody;
            bodyDef.sleepThreshold = 0.2f;
            bodyDef.rotation = b3Quat_identity.copy();
            shapeDef.baseMaterial.friction = 0.9f;
            shapeDef.baseMaterial.rollingResistance = 0.05f;
            shapeDef.updateBodyMass = false;
            shapeDef.density = 1.0f;
            b3HullData[] hulls = new b3HullData[22];
            float y = 1.0f;
            float radius = 0.75f;
            float length = 1.5f;
            for (int i = 0; i < hulls.length; ++i) {
                hulls[i] = b3CreateCylinder(length + 2.0f * radius, radius,
                        y - radius, 6);
                y += length + 2.0f * radius;
                radius *= 0.95f;
            }
            float angularVelocity = -0.5f;
            float z = -70.0f;
            for (int bodyIndex = 0; bodyIndex < 50; ++bodyIndex) {
                bodyDef.position = new b3Pos(0.0f, 1.0f, z);
                b3BodyId body = b3CreateBody(world, bodyDef);
                for (b3HullData hull : hulls) {
                    b3CreateHullShape(body, shapeDef, hull);
                }
                float velocityScale = 0.5f + (0.5f * bodyIndex) / 50.0f;
                b3Body_ApplyMassFromShapes(body);
                b3Pos center = b3Body_GetWorldCenterOfMass(body);
                b3Vec3 omega = new b3Vec3(0.0f, 0.0f,
                        velocityScale * angularVelocity);
                b3Body_SetAngularVelocity(body, omega);
                b3Body_SetLinearVelocity(body,
                        b3Cross(omega, b3SubPos(center, bodyDef.position)));
                copy(focus, body);
                z += 3.0f;
                angularVelocity = -angularVelocity;
            }
            for (b3HullData hull : hulls) {
                b3DestroyHull(hull);
            }
        }

        void close() {
            if (mesh != null) {
                b3DestroyMesh(mesh);
            }
        }
    }

    private static void copy(b3WorldId target, b3WorldId source) {
        target.index1 = source.index1;
        target.generation = source.generation;
    }

    private static void copy(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }
}
