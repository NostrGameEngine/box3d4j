package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalPointVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetName;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenterOfMass;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3LengthSquared;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3World_GetBodyEvents;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyEvents;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BodyMoveEvent;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup and move-event polling port of Events / Move.
 */
public final class MoveEvent {
    private MoveEvent() {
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
        addGround(world, 40.0f);

        b3Pos pivot = new b3Pos(0.0f, 1.0f, 0.0f);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = pivot;
        bodyDef.name = "big box";
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3Vec3 localPivot = b3Body_GetLocalPoint(body, pivot);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.enableHitEvents = true;
        b3BoxHull dynamicBox = b3MakeTransformedBoxHull(0.5f, 10.0f, 0.5f,
                new b3Transform(new b3Vec3(0.0f, 10.0f, 0.0f), b3Quat_identity));
        b3CreateHullShape(body, shapeDef, dynamicBox.base);

        b3Pos center = b3Body_GetWorldCenterOfMass(body);
        b3Vec3 r = b3SubPos(pivot, center);
        float rr = b3LengthSquared(r);
        if (rr > 0.0f) {
            b3Vec3 velocity = new b3Vec3(-10.0f, 0.0f, 0.0f);
            b3Vec3 omega = b3MulSV(1.0f / rr, b3Cross(velocity, r));
            b3Body_SetAngularVelocity(body, omega);
            b3Body_SetLinearVelocity(body, velocity);
        }

        SampleScene.StepHook afterStep = (float timeStep) -> {
            b3BodyEvents events = b3World_GetBodyEvents(world);
            for (int i = 0; i < events.moveCount; ++i) {
                b3BodyMoveEvent event = events.moveEvents[i];
                if (b3Body_IsValid(event.bodyId)) {
                    b3Body_GetName(event.bodyId);
                }
            }
            b3Body_GetLocalPointVelocity(body, localPivot);
        };
        return new SampleScene("move-event", world, body, null, afterStep,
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

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
