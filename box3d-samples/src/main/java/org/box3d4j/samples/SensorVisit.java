package org.box3d4j.samples;

import org.box3d4j.*;

import static org.box3d4j.B3.*;

/** Direct setup and sensor-event behavior port of Events / Sensor Visit. */
public final class SensorVisit {
    private SensorVisit() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 12.5f, 0.0f);
        b3BodyId visitor = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.enableSensorEvents = true;
        b3CreateHullShape(visitor, shapeDef, b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);

        bodyDef.type = b3_kinematicBody;
        bodyDef.position = new b3Pos(0.0f, 2.0f, 0.0f);
        bodyDef.linearVelocity = new b3Vec3();
        b3BodyId sensorBody = b3CreateBody(world, bodyDef);
        shapeDef.isSensor = true;
        shapeDef.enableSensorEvents = true;
        b3ShapeId sensor = b3CreateHullShape(sensorBody, shapeDef,
            b3MakeBoxHull(2.0f, 2.0f, 2.0f).base);

        SampleScene.StepHook afterStep = timeStep -> {
            b3SensorEvents events = b3World_GetSensorEvents(world);
            for (int i = 0; i < events.beginCount; ++i) {
                b3SensorBeginTouchEvent event = events.beginEvents[i];
                if (sameShape(event.sensorShapeId, sensor)) {
                    b3BodyId body = b3Shape_GetBody(event.visitorShapeId);
                    if (b3Body_IsValid(body)) b3DestroyBody(body);
                    break;
                }
            }
        };
        return new SampleScene("sensor-visit", world, visitor, null, afterStep,
            java.util.List.of());
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }

    private static boolean sameShape(b3ShapeId a, b3ShapeId b) {
        return a != null && b != null && a.index1 == b.index1 && a.world0 == b.world0
            && a.generation == b.generation;
    }
}
