package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Shape_GetBody;
import static org.ngengine.box3d4j.B3.b3World_GetSensorEvents;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3SensorBeginTouchEvent;
import org.ngengine.box3d4j.b3SensorEvents;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup and sensor-event behavior port of Events / Sensor Visit.
 */
public final class SensorVisit {
    private SensorVisit() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) {
            debugHooks.applyTo(worldDef);
        }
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

        SampleScene.StepHook afterStep = (float timeStep) -> {
            b3SensorEvents events = b3World_GetSensorEvents(world);
            for (int i = 0; i < events.beginCount; ++i) {
                b3SensorBeginTouchEvent event = events.beginEvents[i];
                if (sameShape(event.sensorShapeId, sensor)) {
                    b3BodyId body = b3Shape_GetBody(event.visitorShapeId);
                    if (b3Body_IsValid(body)) {
                        b3DestroyBody(body);
                    }
                    break;
                }
            }
        };
        return new SampleScene("sensor-visit", world, visitor, null, afterStep,
                java.util.List.of());
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static boolean sameShape(b3ShapeId a, b3ShapeId b) {
        return a != null && b != null && a.index1 == b.index1 && a.world0 == b.world0
                && a.generation == b.generation;
    }
}
