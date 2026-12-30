package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateDistanceJoint;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreatePrismaticJoint;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateWeldJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWeldJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyJoint;
import static org.ngengine.box3d4j.B3.b3Joint_IsValid;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3World_GetJointEvents;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3DistanceJointDef;
import org.ngengine.box3d4j.b3JointDef;
import org.ngengine.box3d4j.b3JointEvent;
import org.ngengine.box3d4j.b3JointEvents;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3PrismaticJointDef;
import org.ngengine.box3d4j.b3RevoluteJointDef;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3WeldJointDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup and threshold-event joint destruction port of Events / Joint.
 */
public final class JointEvent {
    private JointEvent() {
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
        addGround(world, 20.0f);
        b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.enableSleep = false;
        b3BoxHull box = b3MakeBoxHull(1.0f, 1.0f, 0.5f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 1.0f;
        float forceThreshold = 3000.0f;
        float torqueThreshold = 10000.0f;
        float x = -12.5f;
        float y = 10.0f;
        b3BodyId focus;

        bodyDef.position = new b3Pos(x, y, 0.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        focus = body;
        b3CreateHullShape(body, shapeDef, box.base);
        b3DistanceJointDef distance = b3DefaultDistanceJointDef();
        distance.base.bodyIdA = ground;
        distance.base.bodyIdB = body;
        distance.base.localFrameA.p = b3Body_GetLocalPoint(ground,
                new b3Pos(x, y + 3.0f, 0.0f));
        distance.base.localFrameB.p = b3Body_GetLocalPoint(body,
                new b3Pos(x, y + 1.0f, 0.0f));
        distance.length = 2.0f;
        configureThreshold(distance.base, forceThreshold, torqueThreshold, 0);
        b3CreateDistanceJoint(world, distance);

        x += 10.0f;
        bodyDef.position = new b3Pos(x, y, 0.0f);
        body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, shapeDef, box.base);
        b3Pos pivot = new b3Pos(x - 1.0f, y, 0.0f);
        b3PrismaticJointDef prismatic = b3DefaultPrismaticJointDef();
        prismatic.base.bodyIdA = ground;
        prismatic.base.bodyIdB = body;
        prismatic.base.localFrameA.p = b3Body_GetLocalPoint(ground, pivot);
        prismatic.base.localFrameB.p = b3Body_GetLocalPoint(body, pivot);
        configureThreshold(prismatic.base, forceThreshold, torqueThreshold, 2);
        b3CreatePrismaticJoint(world, prismatic);

        x += 5.0f;
        bodyDef.position = new b3Pos(x, y, 0.0f);
        body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, shapeDef, box.base);
        pivot = new b3Pos(x - 1.0f, y, 0.0f);
        b3RevoluteJointDef revolute = b3DefaultRevoluteJointDef();
        revolute.base.bodyIdA = ground;
        revolute.base.bodyIdB = body;
        revolute.base.localFrameA.p = b3Body_GetLocalPoint(ground, pivot);
        revolute.base.localFrameB.p = b3Body_GetLocalPoint(body, pivot);
        configureThreshold(revolute.base, forceThreshold, torqueThreshold, 3);
        b3CreateRevoluteJoint(world, revolute);

        x += 5.0f;
        bodyDef.position = new b3Pos(x, y, 0.0f);
        body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, shapeDef, box.base);
        pivot = new b3Pos(x - 1.0f, y, 0.0f);
        b3WeldJointDef weld = b3DefaultWeldJointDef();
        weld.base.bodyIdA = ground;
        weld.base.bodyIdB = body;
        weld.base.localFrameA.p = b3Body_GetLocalPoint(ground, pivot);
        weld.base.localFrameB.p = b3Body_GetLocalPoint(body, pivot);
        weld.angularHertz = 2.0f;
        weld.angularDampingRatio = 0.5f;
        configureThreshold(weld.base, forceThreshold, torqueThreshold, 4);
        b3CreateWeldJoint(world, weld);

        SampleScene.StepHook afterStep = (float timeStep) -> {
            b3JointEvents events = b3World_GetJointEvents(world);
            for (int i = 0; i < events.count; ++i) {
                b3JointEvent event = events.jointEvents[i];
                if (b3Joint_IsValid(event.jointId)) {
                    b3DestroyJoint(event.jointId, true);
                }
            }
        };
        return new SampleScene("joint-event", world, focus, null, afterStep,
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

    private static void configureThreshold(b3JointDef joint, float force, float torque,
            int index) {
        joint.forceThreshold = force;
        joint.torqueThreshold = torque;
        joint.collideConnected = true;
        joint.userData = index;
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
