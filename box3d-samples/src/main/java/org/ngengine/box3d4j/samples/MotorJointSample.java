package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_ApplyLinearImpulseToCenter;
import static org.ngengine.box3d4j.B3.b3Body_SetTargetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMotorJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultMotorJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetMaxSpringForce;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetMaxSpringTorque;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3MotorJointDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct setup, controls, and animation port of Joints / Motor Joint.
 */
public final class MotorJointSample {
    private MotorJointSample() {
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

        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, groundDef);
        b3WorldTransform[] transform = {
                new b3WorldTransform(new b3Pos(0.0f, 10.0f, 0.0f), b3Quat_identity)
        };

        b3BodyDef targetDef = b3DefaultBodyDef();
        targetDef.type = b3_kinematicBody;
        targetDef.position = new b3Pos(transform[0].p);
        b3BodyId target = b3CreateBody(world, targetDef);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(transform[0].p);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, b3DefaultShapeDef(), b3MakeBoxHull(1.0f, 0.25f, 0.25f).base);

        float[] maxForce = { 400000.0f };
        float[] maxTorque = { 500000.0f };
        b3MotorJointDef motorDef = b3DefaultMotorJointDef();
        motorDef.base.bodyIdA = target;
        motorDef.base.bodyIdB = body;
        motorDef.linearHertz = 4.0f;
        motorDef.linearDampingRatio = 0.7f;
        motorDef.angularHertz = 4.0f;
        motorDef.angularDampingRatio = 0.7f;
        motorDef.maxSpringForce = maxForce[0];
        motorDef.maxSpringTorque = maxTorque[0];
        b3JointId joint = b3CreateMotorJoint(world, motorDef);

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(-2.0f, 2.0f, 0.0f);
        b3BodyId springBody = b3CreateBody(world, bodyDef);
        b3CreateHullShape(springBody, b3DefaultShapeDef(), b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);
        motorDef = b3DefaultMotorJointDef();
        motorDef.base.bodyIdA = ground;
        motorDef.base.bodyIdB = springBody;
        motorDef.base.localFrameA.p = new b3Vec3(-1.75f, 3.25f, 0.0f);
        motorDef.base.localFrameB.p = new b3Vec3(0.25f, 0.25f, 0.0f);
        motorDef.base.collideConnected = true;
        motorDef.linearHertz = 7.5f;
        motorDef.linearDampingRatio = 0.7f;
        motorDef.angularHertz = 7.5f;
        motorDef.angularDampingRatio = 0.7f;
        motorDef.maxSpringForce = 200000.0f;
        motorDef.maxSpringTorque = 10000.0f;
        b3CreateMotorJoint(world, motorDef);

        float[] speed = { 0.0f };
        float[] time = { 0.0f };
        SampleScene.StepHook hook = (float timeStep) -> {
            if (timeStep <= 0.0f) {
                return;
            }
            time[0] += speed[0] * timeStep;
            b3Pos offset = new b3Pos(
                    6.0f * (float) Math.sin(2.0f * time[0]),
                    10.0f + 4.0f * (float) Math.sin(time[0]), 0.0f);
            transform[0] = new b3WorldTransform(offset,
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 2.0f * time[0]));
            b3Body_SetTargetTransform(target, transform[0], timeStep, true);
        };
        List<SampleControl> controls = List.of(
                SampleControl.decimal("speed", "Speed", () -> speed[0], (Float value) -> speed[0] = value,
                        -5.0f, 5.0f, 1.0f),
                SampleControl.decimal("max-force", "Max Force", () -> maxForce[0], (Float value) -> {
                    maxForce[0] = value;
                    b3MotorJoint_SetMaxSpringForce(joint, value);
                }, 0.0f, 1000000.0f, 50000.0f),
                SampleControl.decimal("max-torque", "Max Torque", () -> maxTorque[0], (Float value) -> {
                    maxTorque[0] = value;
                    b3MotorJoint_SetMaxSpringTorque(joint, value);
                }, 0.0f, 1000000.0f, 50000.0f),
                SampleControl.action("impulse", "Apply Impulse", () -> b3Body_ApplyLinearImpulseToCenter(body,
                        new b3Vec3(100000.0f, 0.0f, 0.0f), true)));
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> SampleOverlaySupport.drawAxes(sink, transform[0],
                1.0f);
        return new SampleScene("motor-joint", world, body, hook, null, controls,
                true, null, overlay);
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
