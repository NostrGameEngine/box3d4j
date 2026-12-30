package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreatePrismaticJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3Joint_WakeBodies;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_EnableLimit;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetLimits;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetMaxMotorForce;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetTargetTranslation;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3PrismaticJointDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup and controls port of Joints / Prismatic.
 */
public final class PrismaticJointSample {
    private PrismaticJointSample() {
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
        bodyDef.gravityScale = 0.0f;
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, b3DefaultShapeDef(), b3MakeBoxHull(0.5f, 1.5f, 0.25f).base);

        float[] target = { 0.0f };
        float[] speed = { 0.0f };
        float[] force = { 20.0f };
        float[] hertz = { 2.0f };
        float[] damping = { 0.7f };
        float[] lower = { -1.0f };
        float[] upper = { 1.0f };
        boolean[] spring = { true };
        boolean[] motor = { false };
        boolean[] limit = { false };
        b3PrismaticJointDef jointDef = b3DefaultPrismaticJointDef();
        jointDef.base.bodyIdA = ground;
        jointDef.base.bodyIdB = body;
        jointDef.base.localFrameA.p = new b3Vec3(0.0f, 6.5f, 0.0f);
        jointDef.base.localFrameB.p = new b3Vec3(0.0f, 1.5f, 0.0f);
        jointDef.base.constraintHertz = 120.0f;
        jointDef.enableLimit = limit[0];
        jointDef.lowerTranslation = lower[0];
        jointDef.upperTranslation = upper[0];
        jointDef.enableSpring = spring[0];
        jointDef.hertz = hertz[0];
        jointDef.dampingRatio = damping[0];
        jointDef.targetTranslation = target[0];
        jointDef.enableMotor = motor[0];
        jointDef.maxMotorForce = force[0];
        jointDef.motorSpeed = speed[0];
        b3JointId joint = b3CreatePrismaticJoint(world, jointDef);

        List<SampleControl> controls = List.of(
                SampleControl.toggle("limit", "Limit", () -> limit[0], (Boolean value) -> {
                    limit[0] = value;
                    b3PrismaticJoint_EnableLimit(joint, value);
                    b3Joint_WakeBodies(joint);
                }),
                SampleControl.decimal("lower", "Lower Translation", () -> lower[0], (Float value) -> {
                    lower[0] = Math.min(value, upper[0]);
                    b3PrismaticJoint_SetLimits(joint, lower[0], upper[0]);
                    b3Joint_WakeBodies(joint);
                }, -10.0f, 10.0f, 0.5f, 1),
                SampleControl.decimal("upper", "Upper Translation", () -> upper[0], (Float value) -> {
                    upper[0] = Math.max(value, lower[0]);
                    b3PrismaticJoint_SetLimits(joint, lower[0], upper[0]);
                    b3Joint_WakeBodies(joint);
                }, -10.0f, 10.0f, 0.5f, 1),
                SampleControl.toggle("motor", "Motor", () -> motor[0], (Boolean value) -> {
                    motor[0] = value;
                    b3PrismaticJoint_EnableMotor(joint, value);
                    b3Joint_WakeBodies(joint);
                }),
                SampleControl.decimal("force", "Max Force", () -> force[0], (Float value) -> {
                    force[0] = value;
                    b3PrismaticJoint_SetMaxMotorForce(joint, value);
                    b3Joint_WakeBodies(joint);
                }, 0.0f, 100000.0f, 1000.0f),
                SampleControl.decimal("speed", "Speed", () -> speed[0], (Float value) -> {
                    speed[0] = value;
                    b3PrismaticJoint_SetMotorSpeed(joint, value);
                    b3Joint_WakeBodies(joint);
                }, -10.0f, 10.0f, 1.0f),
                SampleControl.toggle("spring", "Spring", () -> spring[0], (Boolean value) -> {
                    spring[0] = value;
                    b3PrismaticJoint_EnableSpring(joint, value);
                    b3Joint_WakeBodies(joint);
                }),
                SampleControl.decimal("hertz", "Hertz", () -> hertz[0], (Float value) -> {
                    hertz[0] = value;
                    b3PrismaticJoint_SetSpringHertz(joint, value);
                    b3Joint_WakeBodies(joint);
                }, 0.0f, 10.0f, 0.5f, 1),
                SampleControl.decimal("damping", "Damping", () -> damping[0], (Float value) -> {
                    damping[0] = value;
                    b3PrismaticJoint_SetSpringDampingRatio(joint, value);
                    b3Joint_WakeBodies(joint);
                }, 0.0f, 2.0f, 0.1f, 1),
                SampleControl.decimal("translation", "Translation", () -> target[0], (Float value) -> {
                    target[0] = value;
                    b3PrismaticJoint_SetTargetTranslation(joint, value);
                    b3Joint_WakeBodies(joint);
                }, -20.0f, 20.0f, 1.0f, 1));
        return new SampleScene("prismatic-joint", world, body, null, controls);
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
