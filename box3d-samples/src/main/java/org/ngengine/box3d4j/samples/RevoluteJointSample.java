package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3Joint_WakeBodies;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableLimit;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetLimits;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetTargetAngle;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3RevoluteJointDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup and controls port of Joints / Revolute.
 */
public final class RevoluteJointSample {
    private RevoluteJointSample() {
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
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 4.0f, 0.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, b3DefaultShapeDef(), b3MakeBoxHull(0.5f, 1.5f, 0.25f).base);

        float[] target = { 0.0f };
        float[] speed = { 0.0f };
        float[] torque = { 5000.0f };
        float[] hertz = { 2.0f };
        float[] damping = { 0.7f };
        float[] lower = { -35.0f };
        float[] upper = { 35.0f };
        boolean[] spring = { false };
        boolean[] motor = { false };
        boolean[] limit = { false };
        b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
        jointDef.base.bodyIdA = ground;
        jointDef.base.bodyIdB = body;
        jointDef.base.localFrameA.p = new b3Vec3(0.0f, 6.5f, 0.0f);
        jointDef.base.localFrameB.p = new b3Vec3(0.0f, 1.5f, 0.0f);
        jointDef.base.drawScale = 2.0f;
        jointDef.enableLimit = limit[0];
        jointDef.lowerAngle = B3_DEG_TO_RAD * lower[0];
        jointDef.upperAngle = B3_DEG_TO_RAD * upper[0];
        jointDef.enableSpring = spring[0];
        jointDef.hertz = hertz[0];
        jointDef.dampingRatio = damping[0];
        jointDef.enableMotor = motor[0];
        jointDef.maxMotorTorque = torque[0];
        jointDef.motorSpeed = speed[0];
        b3JointId joint = b3CreateRevoluteJoint(world, jointDef);

        List<SampleControl> controls = List.of(
                SampleControl.toggle("limit", "Limit", () -> limit[0], (Boolean value) -> {
                    limit[0] = value;
                    b3RevoluteJoint_EnableLimit(joint, value);
                    b3Joint_WakeBodies(joint);
                }),
                SampleControl.decimal("lower", "Lower Angle", () -> lower[0], (Float value) -> {
                    lower[0] = Math.min(value, upper[0]);
                    b3RevoluteJoint_SetLimits(joint, B3_DEG_TO_RAD * lower[0], B3_DEG_TO_RAD * upper[0]);
                    b3Joint_WakeBodies(joint);
                }, -180.0f, 180.0f, 5.0f),
                SampleControl.decimal("upper", "Upper Angle", () -> upper[0], (Float value) -> {
                    upper[0] = Math.max(value, lower[0]);
                    b3RevoluteJoint_SetLimits(joint, B3_DEG_TO_RAD * lower[0], B3_DEG_TO_RAD * upper[0]);
                    b3Joint_WakeBodies(joint);
                }, -180.0f, 180.0f, 5.0f),
                SampleControl.toggle("motor", "Motor", () -> motor[0], (Boolean value) -> {
                    motor[0] = value;
                    b3RevoluteJoint_EnableMotor(joint, value);
                    b3Joint_WakeBodies(joint);
                }),
                SampleControl.decimal("torque", "Max Torque", () -> torque[0], (Float value) -> {
                    torque[0] = value;
                    b3RevoluteJoint_SetMaxMotorTorque(joint, value);
                    b3Joint_WakeBodies(joint);
                }, 0.0f, 50000.0f, 1000.0f),
                SampleControl.decimal("speed", "Speed", () -> speed[0], (Float value) -> {
                    speed[0] = value;
                    b3RevoluteJoint_SetMotorSpeed(joint, value);
                    b3Joint_WakeBodies(joint);
                }, -10.0f, 10.0f, 1.0f),
                SampleControl.toggle("spring", "Spring", () -> spring[0], (Boolean value) -> {
                    spring[0] = value;
                    b3RevoluteJoint_EnableSpring(joint, value);
                    b3Joint_WakeBodies(joint);
                }),
                SampleControl.decimal("hertz", "Hertz", () -> hertz[0], (Float value) -> {
                    hertz[0] = value;
                    b3RevoluteJoint_SetSpringHertz(joint, value);
                    b3Joint_WakeBodies(joint);
                }, 0.0f, 10.0f, 0.5f, 1),
                SampleControl.decimal("damping", "Damping", () -> damping[0], (Float value) -> {
                    damping[0] = value;
                    b3RevoluteJoint_SetSpringDampingRatio(joint, value);
                    b3Joint_WakeBodies(joint);
                }, 0.0f, 2.0f, 0.1f, 1),
                SampleControl.decimal("rotation", "Rotation", () -> target[0], (Float value) -> {
                    target[0] = value;
                    b3RevoluteJoint_SetTargetAngle(joint, B3_DEG_TO_RAD * value);
                    b3Joint_WakeBodies(joint);
                }, -180.0f, 180.0f, 5.0f));
        return new SampleScene("revolute-joint", world, body, null, controls);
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
        b3BodyDef def = b3DefaultBodyDef();
        def.name = "ground";
        def.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, def);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
