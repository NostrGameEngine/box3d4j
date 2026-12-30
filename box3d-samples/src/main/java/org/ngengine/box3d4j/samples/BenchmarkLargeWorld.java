package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct release-size port of Benchmark / Large World (1000 by 1000 static floor).
 */
public final class BenchmarkLargeWorld {
    public static final int GRID_COUNT = 1000;
    public static final int SPHERE_COUNT = 100;
    public static final int DROP_INTERVAL = 5;
    public static final float CELL_SIZE = 10.0f;

    private BenchmarkLargeWorld() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        int floorCount = GRID_COUNT * GRID_COUNT;
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.capacity.staticShapeCount = floorCount;
        worldDef.capacity.staticBodyCount = floorCount;
        worldDef.capacity.dynamicShapeCount = SPHERE_COUNT;
        worldDef.capacity.dynamicBodyCount = SPHERE_COUNT;
        worldDef.capacity.contactCount = Math.max(1024, 8 * SPHERE_COUNT);
        if (hooks != null) {
            hooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        State state = new State(world);
        state.createFloor();
        return new SampleScene("benchmark-large-world", world, state.focus,
                (float timeStep) -> state.beforeStep(), null, List.of(), true, null,
                SampleOverlaySupport.axes(
                        new b3WorldTransform(new b3Pos(0.0f, 0.1f, 0.0f), b3Quat_identity), 2.0f));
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
        final b3BodyId focus = new b3BodyId();
        int spheresDropped;
        int stepCount;

        State(b3WorldId world) {
            this.world = world;
        }

        void createFloor() {
            float halfSpan = 0.5f * CELL_SIZE * GRID_COUNT;
            b3BoxHull box = b3MakeBoxHull(0.5f * CELL_SIZE, 0.25f,
                    0.5f * CELL_SIZE);
            b3BodyDef bodyDef = b3DefaultBodyDef();
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.invokeContactCreation = true;
            for (int i = 0; i < GRID_COUNT; ++i) {
                float x = -halfSpan + (i + 0.5f) * CELL_SIZE;
                for (int j = 0; j < GRID_COUNT; ++j) {
                    float z = -halfSpan + (j + 0.5f) * CELL_SIZE;
                    bodyDef.position = new b3Pos(x, 0.0f, z);
                    b3BodyId body = b3CreateBody(world, bodyDef);
                    b3CreateHullShape(body, shapeDef, box.base);
                }
            }
        }

        void beforeStep() {
            if (spheresDropped < SPHERE_COUNT && stepCount != 0
                    && stepCount % DROP_INTERVAL == 0) {
                int side = 1;
                while (side * side < SPHERE_COUNT) {
                    ++side;
                }
                int index = spheresDropped;
                int gridX = index % side;
                int gridZ = index / side;
                float halfSpan = 0.5f * CELL_SIZE * GRID_COUNT;
                float inset = 0.2f * halfSpan;
                float usable = 2.0f * halfSpan - 2.0f * inset;
                float x = -halfSpan + inset + (gridX + 0.5f) * (usable / side);
                float z = -halfSpan + inset + (gridZ + 0.5f) * (usable / side);
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos(x, 1.5f, z);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateSphereShape(body, b3DefaultShapeDef(),
                        new b3Sphere(b3Vec3_zero, 0.5f));
                copy(focus, body);
                ++spheresDropped;
            }
            ++stepCount;
        }

        private static void copy(b3BodyId target, b3BodyId source) {
            target.index1 = source.index1;
            target.world0 = source.world0;
            target.generation = source.generation;
        }
    }
}
