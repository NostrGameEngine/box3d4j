package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphericalJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3Joint_WakeBodies;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableConeLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableTwistLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetConeLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetMotorVelocity;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetTargetRotation;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetTwistLimits;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.ArrayList;
import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3SphericalJointDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup and controls port of Joints / Spherical.
 */
public final class SphericalJointSample {
    private SphericalJointSample() {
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
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 100.0f;
        b3CreateHullShape(body, shapeDef, b3MakeBoxHull(0.5f, 1.5f, 0.25f).base);

        float[] targetRotation = { 0.0f, 0.0f, 0.0f };
        float[] motorVelocity = { 0.0f, 0.0f, 0.0f };
        float[] motorTorque = { 20.0f };
        float[] hertz = { 2.0f };
        float[] damping = { 0.7f };
        float[] cone = { 30.0f };
        float[] lower = { -35.0f };
        float[] upper = { 35.0f };
        boolean[] spring = { true };
        boolean[] motor = { false };
        boolean[] twist = { false };
        boolean[] coneLimit = { false };
        b3SphericalJointDef jointDef = b3DefaultSphericalJointDef();
        jointDef.base.bodyIdA = ground;
        jointDef.base.bodyIdB = body;
        jointDef.base.drawScale = 2.0f;
        jointDef.base.localFrameA.p = new b3Vec3(0.0f, 6.5f, 0.0f);
        jointDef.base.localFrameB.p = new b3Vec3(0.0f, 1.5f, 0.0f);
        jointDef.enableConeLimit = coneLimit[0];
        jointDef.coneAngle = B3_DEG_TO_RAD * cone[0];
        jointDef.enableTwistLimit = twist[0];
        jointDef.lowerTwistAngle = B3_DEG_TO_RAD * lower[0];
        jointDef.upperTwistAngle = B3_DEG_TO_RAD * upper[0];
        jointDef.enableSpring = spring[0];
        jointDef.hertz = hertz[0];
        jointDef.dampingRatio = damping[0];
        jointDef.enableMotor = motor[0];
        jointDef.maxMotorTorque = motorTorque[0];
        jointDef.motorVelocity = new b3Vec3();
        b3JointId joint = b3CreateSphericalJoint(world, jointDef);

        List<SampleControl> controls = new ArrayList<>();
        controls.add(SampleControl.toggle("cone-limit", "Cone Limit", () -> coneLimit[0], (Boolean value) -> {
            coneLimit[0] = value;
            b3SphericalJoint_EnableConeLimit(joint, value);
            b3Joint_WakeBodies(joint);
        }));
        controls.add(SampleControl.decimal("cone-angle", "Cone Angle", () -> cone[0], (Float value) -> {
            cone[0] = value;
            b3SphericalJoint_SetConeLimit(joint, B3_DEG_TO_RAD * value);
            b3Joint_WakeBodies(joint);
        }, 0.0f, 90.0f, 5.0f));
        controls.add(SampleControl.toggle("twist-limit", "Twist Limit", () -> twist[0], (Boolean value) -> {
            twist[0] = value;
            b3SphericalJoint_EnableTwistLimit(joint, value);
            b3Joint_WakeBodies(joint);
        }));
        controls.add(SampleControl.decimal("lower-twist", "Lower Twist", () -> lower[0], (Float value) -> {
            lower[0] = Math.min(value, upper[0]);
            b3SphericalJoint_SetTwistLimits(joint, B3_DEG_TO_RAD * lower[0], B3_DEG_TO_RAD * upper[0]);
            b3Joint_WakeBodies(joint);
        }, -180.0f, 180.0f, 5.0f));
        controls.add(SampleControl.decimal("upper-twist", "Upper Twist", () -> upper[0], (Float value) -> {
            upper[0] = Math.max(value, lower[0]);
            b3SphericalJoint_SetTwistLimits(joint, B3_DEG_TO_RAD * lower[0], B3_DEG_TO_RAD * upper[0]);
            b3Joint_WakeBodies(joint);
        }, -180.0f, 180.0f, 5.0f));
        controls.add(SampleControl.toggle("motor", "Motor", () -> motor[0], (Boolean value) -> {
            motor[0] = value;
            b3SphericalJoint_EnableMotor(joint, value);
            b3Joint_WakeBodies(joint);
        }));
        controls.add(
                SampleControl.decimal("max-torque", "Max Torque", () -> motorTorque[0], (Float value) -> {
                    motorTorque[0] = value;
                    b3SphericalJoint_SetMaxMotorTorque(joint, value);
                    b3Joint_WakeBodies(joint);
                }, 0.0f, 10000.0f, 100.0f));
        for (int axis = 0; axis < 3; ++axis) {
            final int component = axis;
            controls.add(SampleControl.decimal("motor-v" + axis, "Motor V" + axis,
                    () -> motorVelocity[component], (Float value) -> {
                        motorVelocity[component] = value;
                        b3SphericalJoint_SetMotorVelocity(joint,
                                new b3Vec3(motorVelocity[0], motorVelocity[1], motorVelocity[2]));
                        b3Joint_WakeBodies(joint);
                    }, -10.0f, 10.0f, 1.0f));
        }
        controls.add(SampleControl.toggle("spring", "Spring", () -> spring[0], (Boolean value) -> {
            spring[0] = value;
            b3SphericalJoint_EnableSpring(joint, value);
            b3Joint_WakeBodies(joint);
        }));
        controls.add(SampleControl.decimal("hertz", "Hertz", () -> hertz[0], (Float value) -> {
            hertz[0] = value;
            b3SphericalJoint_SetSpringHertz(joint, value);
            b3Joint_WakeBodies(joint);
        }, 0.0f, 10.0f, 0.5f, 1));
        controls.add(SampleControl.decimal("damping", "Damping", () -> damping[0], (Float value) -> {
            damping[0] = value;
            b3SphericalJoint_SetSpringDampingRatio(joint, value);
            b3Joint_WakeBodies(joint);
        }, 0.0f, 2.0f, 0.1f, 1));
        for (int axis = 0; axis < 3; ++axis) {
            final int component = axis;
            controls.add(SampleControl.decimal("rotation-" + axis, "Rotation " + axis,
                    () -> targetRotation[component], (Float value) -> {
                        targetRotation[component] = value;
                        b3Quat qx = b3MakeQuatFromAxisAngle(b3Vec3_axisX,
                                B3_DEG_TO_RAD * targetRotation[0]);
                        b3Quat qy = b3MakeQuatFromAxisAngle(b3Vec3_axisY,
                                B3_DEG_TO_RAD * targetRotation[1]);
                        b3Quat qz = b3MakeQuatFromAxisAngle(b3Vec3_axisZ,
                                B3_DEG_TO_RAD * targetRotation[2]);
                        b3SphericalJoint_SetTargetRotation(joint, b3MulQuat(qz, b3MulQuat(qy, qx)));
                        b3Joint_WakeBodies(joint);
                    }, -180.0f, 180.0f, 5.0f));
        }
        return new SampleScene("spherical-joint", world, body, null, controls);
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
