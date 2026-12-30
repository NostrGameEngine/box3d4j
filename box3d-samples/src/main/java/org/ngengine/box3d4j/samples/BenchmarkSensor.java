package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3MakeDebugColor;
import static org.ngengine.box3d4j.B3.b3Shape_GetBody;
import static org.ngengine.box3d4j.B3.b3Shape_GetSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3Shape_GetUserData;
import static org.ngengine.box3d4j.B3.b3Shape_IsSensor;
import static org.ngengine.box3d4j.B3.b3Shape_IsValid;
import static org.ngengine.box3d4j.B3.b3Shape_SetSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_GetSensorEvents;
import static org.ngengine.box3d4j.B3.b3World_SetCustomFilterCallback;
import static org.ngengine.box3d4j.B3.b3_colorFuchsia;
import static org.ngengine.box3d4j.B3.b3_colorLime;
import static org.ngengine.box3d4j.B3.b3_debugMaterialMetallic;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3SensorBeginTouchEvent;
import org.ngengine.box3d4j.b3SensorEvents;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3SurfaceMaterial;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct release-size port of Benchmark / Sensor.
 */
public final class BenchmarkSensor {
    private static final int COLUMN_COUNT = 40;
    private static final int ROW_COUNT = 40;

    private BenchmarkSensor() {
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
        b3World_SetCustomFilterCallback(world, State::filter, state);
        state.create();
        return new SampleScene("benchmark-sensor", world, state.focus,
                null, (float timeStep) -> state.afterStep(), List.of());
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static final class ShapeData {
        final int row;
        final boolean active;

        ShapeData(int row, boolean active) {
            this.row = row;
            this.active = active;
        }
    }

    private static final class State {
        final b3WorldId world;
        final b3BodyId focus = new b3BodyId();
        final ShapeData activeSensor = new ShapeData(0, true);
        final ShapeData[] passiveSensors = new ShapeData[ROW_COUNT];
        final SampleRandom random = new SampleRandom(42);
        final int filterRow = ROW_COUNT >> 1;
        int stepCount;
        int maxBeginCount;
        int maxEndCount;

        State(b3WorldId world) {
            this.world = world;
        }

        void create() {
            float gridSize = 3.0f;
            b3BoxHull activeBox = b3MakeCubeHull(0.48f * gridSize);
            b3BodyDef bodyDef = b3DefaultBodyDef();
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.isSensor = true;
            shapeDef.enableSensorEvents = true;
            shapeDef.userData = activeSensor;
            shapeDef.baseMaterial.customColor = b3MakeDebugColor(0x505050, b3_debugMaterialMetallic);
            float x = -40.0f * gridSize;
            for (int i = 0; i < 81; ++i) {
                bodyDef.position = new b3Pos(x, 0.0f, 0.0f);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateHullShape(body, shapeDef, activeBox.base);
                x += gridSize;
            }

            float shift = 5.0f;
            float xCenter = 0.5f * shift * COLUMN_COUNT;
            b3BoxHull passiveBox = b3MakeCubeHull(0.5f);
            bodyDef = b3DefaultBodyDef();
            shapeDef = b3DefaultShapeDef();
            shapeDef.isSensor = true;
            shapeDef.enableSensorEvents = true;
            for (int row = 0; row < ROW_COUNT; ++row) {
                ShapeData data = new ShapeData(row, false);
                passiveSensors[row] = data;
                shapeDef.userData = data;
                shapeDef.enableCustomFiltering = row == filterRow;
                shapeDef.baseMaterial.customColor = row == filterRow ? b3_colorFuchsia : 0;
                float y = row * shift + 10.0f;
                for (int column = 0; column < COLUMN_COUNT; ++column) {
                    bodyDef.position = new b3Pos(column * shift - xCenter, y, 0.0f);
                    b3BodyId body = b3CreateBody(world, bodyDef);
                    b3CreateHullShape(body, shapeDef, passiveBox.base);
                }
            }
        }

        void createRow(float y) {
            float shift = 5.0f;
            float xCenter = 0.5f * shift * COLUMN_COUNT;
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.gravityScale = 0.0f;
            bodyDef.linearVelocity = new b3Vec3(0.0f, -5.0f, 0.0f);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.enableSensorEvents = true;
            b3Sphere sphere = new b3Sphere(b3Vec3_zero, 0.5f);
            for (int i = 0; i < COLUMN_COUNT; ++i) {
                float yOffset = random.range(-1.0f, 1.0f);
                bodyDef.position = new b3Pos(shift * i - xCenter, y + yOffset, 0.0f);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateSphereShape(body, shapeDef, sphere);
                copy(focus, body);
            }
        }

        void afterStep() {
            ++stepCount;
            b3SensorEvents events = b3World_GetSensorEvents(world);
            Map<Long, b3BodyId> zombies = new LinkedHashMap<>();
            for (int i = 0; i < events.beginCount; ++i) {
                b3SensorBeginTouchEvent event = events.beginEvents[i];
                ShapeData data = (ShapeData) b3Shape_GetUserData(event.sensorShapeId);
                if (data.active) {
                    b3BodyId body = b3Shape_GetBody(event.visitorShapeId);
                    zombies.put(bodyKey(body), body);
                } else {
                    if (data.row == filterRow) {
                        throw new IllegalStateException("custom sensor filter admitted the filtered row");
                    }
                    b3SurfaceMaterial material = b3Shape_GetSurfaceMaterial(event.visitorShapeId);
                    material.customColor = b3_colorLime;
                    b3Shape_SetSurfaceMaterial(event.visitorShapeId, material);
                }
            }
            for (int i = 0; i < events.endCount; ++i) {
                b3ShapeId visitor = events.endEvents[i].visitorShapeId;
                if (!b3Shape_IsValid(visitor)) {
                    continue;
                }
                b3SurfaceMaterial material = b3Shape_GetSurfaceMaterial(visitor);
                material.customColor = 0;
                b3Shape_SetSurfaceMaterial(visitor, material);
            }
            for (b3BodyId body : zombies.values()) {
                if (b3Body_IsValid(body)) {
                    b3DestroyBody(body);
                }
            }
            if ((stepCount & 0x1F) == 0) {
                createRow(10.0f + ROW_COUNT * 5.0f);
            }
            maxBeginCount = Math.max(maxBeginCount, events.beginCount);
            maxEndCount = Math.max(maxEndCount, events.endCount);
        }

        static boolean filter(b3ShapeId idA, b3ShapeId idB, Object context) {
            State state = (State) context;
            ShapeData data = null;
            if (b3Shape_IsSensor(idA)) {
                data = (ShapeData) b3Shape_GetUserData(idA);
            } else if (b3Shape_IsSensor(idB)) {
                data = (ShapeData) b3Shape_GetUserData(idB);
            }
            return data == null || data.active || data.row != state.filterRow;
        }

        private static long bodyKey(b3BodyId body) {
            return ((long) body.world0 << 48) ^ ((long) body.generation << 32)
                    ^ (body.index1 & 0xFFFFFFFFL);
        }

        private static void copy(b3BodyId target, b3BodyId source) {
            target.index1 = source.index1;
            target.world0 = source.world0;
            target.generation = source.generation;
        }
    }
}
