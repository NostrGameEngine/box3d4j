package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.b3ComputeQuatBetweenUnitVectors;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWheelJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWheelJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3Joint_WakeBodies;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSpinMotor;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSteering;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSteeringLimit;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSuspension;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSuspensionLimit;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetMaxSpinTorque;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSpinMotorSpeed;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSteeringHertz;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSteeringLimits;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSuspensionDampingRatio;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSuspensionHertz;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSuspensionLimits;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetTargetSteeringAngle;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.ArrayList;
import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WheelJointDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup and controls port of Joints / Wheel.
 */
public final class WheelJointSample {
    private WheelJointSample() {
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
        bodyDef.position = new b3Pos(0.0f, 2.0f, 0.0f);
        bodyDef.rotation = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisY, b3Vec3_axisZ);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3HullData hull = b3CreateCylinder(0.25f, 0.4f, 0.0f, 12);
        b3CreateHullShape(body, b3DefaultShapeDef(), hull);
        b3DestroyHull(hull);

        float[] spinSpeed = { 0.0f };
        float[] maxSpinTorque = { 20.0f };
        float[] suspensionHertz = { 2.0f };
        float[] suspensionDamping = { 0.7f };
        float[] lowerTranslation = { -1.0f };
        float[] upperTranslation = { 1.0f };
        boolean[] suspension = { false };
        boolean[] spinMotor = { false };
        boolean[] suspensionLimit = { false };
        boolean[] steering = { false };
        boolean[] steeringLimit = { false };
        float[] steeringHertz = { 1.0f };
        float[] steeringDamping = { 0.7f };
        float[] lowerSteering = { -45.0f };
        float[] upperSteering = { 45.0f };
        float[] maxSteeringTorque = { 20.0f };
        float[] targetSteering = { 0.0f };
        b3WheelJointDef jointDef = b3DefaultWheelJointDef();
        jointDef.base.bodyIdA = ground;
        jointDef.base.bodyIdB = body;
        jointDef.base.localFrameA.p = new b3Vec3(0.0f, 3.0f, 0.0f);
        jointDef.base.localFrameA.q = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisX, b3Vec3_axisY);
        jointDef.base.localFrameB.p = new b3Vec3();
        jointDef.base.localFrameB.q = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisY);
        jointDef.base.collideConnected = true;
        jointDef.enableSuspensionLimit = suspensionLimit[0];
        jointDef.lowerSuspensionLimit = lowerTranslation[0];
        jointDef.upperSuspensionLimit = upperTranslation[0];
        jointDef.enableSuspensionSpring = suspension[0];
        jointDef.suspensionHertz = suspensionHertz[0];
        jointDef.suspensionDampingRatio = suspensionDamping[0];
        jointDef.enableSpinMotor = spinMotor[0];
        jointDef.maxSpinTorque = maxSpinTorque[0];
        jointDef.spinSpeed = spinSpeed[0];
        jointDef.enableSteering = steering[0];
        jointDef.steeringHertz = steeringHertz[0];
        jointDef.steeringDampingRatio = steeringDamping[0];
        jointDef.targetSteeringAngle = B3_DEG_TO_RAD * targetSteering[0];
        jointDef.maxSteeringTorque = maxSteeringTorque[0];
        jointDef.enableSteeringLimit = steeringLimit[0];
        jointDef.lowerSteeringLimit = B3_DEG_TO_RAD * lowerSteering[0];
        jointDef.upperSteeringLimit = B3_DEG_TO_RAD * upperSteering[0];
        b3JointId joint = b3CreateWheelJoint(world, jointDef);

        List<SampleControl> controls = new ArrayList<>();
        controls.add(SampleControl.toggle("suspension-limit", "Suspension Limit", () -> suspensionLimit[0],
                (Boolean value) -> {
                    suspensionLimit[0] = value;
                    b3WheelJoint_EnableSuspensionLimit(joint, value);
                    b3Joint_WakeBodies(joint);
                }));
        controls.add(SampleControl.decimal("suspension-min", "Suspension Min", () -> lowerTranslation[0],
                (Float value) -> {
                    lowerTranslation[0] = Math.min(value, upperTranslation[0]);
                    b3WheelJoint_SetSuspensionLimits(joint, lowerTranslation[0], upperTranslation[0]);
                    b3Joint_WakeBodies(joint);
                }, -10.0f, 10.0f, 0.5f, 1));
        controls.add(SampleControl.decimal("suspension-max", "Suspension Max", () -> upperTranslation[0],
                (Float value) -> {
                    upperTranslation[0] = Math.max(value, lowerTranslation[0]);
                    b3WheelJoint_SetSuspensionLimits(joint, lowerTranslation[0], upperTranslation[0]);
                    b3Joint_WakeBodies(joint);
                }, -10.0f, 10.0f, 0.5f, 1));
        controls.add(SampleControl.toggle("spin-motor", "Motor", () -> spinMotor[0], (Boolean value) -> {
            spinMotor[0] = value;
            b3WheelJoint_EnableSpinMotor(joint, value);
            b3Joint_WakeBodies(joint);
        }));
        controls.add(
                SampleControl.decimal("spin-torque", "Max Spin Torque", () -> maxSpinTorque[0],
                        (Float value) -> {
                            maxSpinTorque[0] = value;
                            b3WheelJoint_SetMaxSpinTorque(joint, value);
                            b3Joint_WakeBodies(joint);
                        }, 0.0f, 100.0f, 5.0f));
        controls.add(SampleControl.decimal("spin-speed", "Spin Speed", () -> spinSpeed[0], (Float value) -> {
            spinSpeed[0] = value;
            b3WheelJoint_SetSpinMotorSpeed(joint, value);
            b3Joint_WakeBodies(joint);
        }, -10.0f, 10.0f, 1.0f));
        controls.add(SampleControl.toggle("suspension", "Suspension Spring", () -> suspension[0],
                (Boolean value) -> {
                    suspension[0] = value;
                    b3WheelJoint_EnableSuspension(joint, value);
                    b3Joint_WakeBodies(joint);
                }));
        controls.add(SampleControl.decimal("suspension-hertz", "Suspension Hertz", () -> suspensionHertz[0],
                (Float value) -> {
                    suspensionHertz[0] = value;
                    b3WheelJoint_SetSuspensionHertz(joint, value);
                    b3Joint_WakeBodies(joint);
                }, 0.0f, 10.0f, 0.5f, 1));
        controls.add(SampleControl.decimal("suspension-damping", "Suspension Damping",
                () -> suspensionDamping[0], (Float value) -> {
                    suspensionDamping[0] = value;
                    b3WheelJoint_SetSuspensionDampingRatio(joint, value);
                    b3Joint_WakeBodies(joint);
                }, 0.0f, 2.0f, 0.1f, 1));
        controls.add(SampleControl.toggle("steering", "Steering", () -> steering[0], (Boolean value) -> {
            steering[0] = value;
            b3WheelJoint_EnableSteering(joint, value);
            b3Joint_WakeBodies(joint);
        }));
        controls.add(
                SampleControl.decimal("steering-hertz", "Steering Hertz", () -> steeringHertz[0],
                        (Float value) -> {
                            steeringHertz[0] = value;
                            b3WheelJoint_SetSteeringHertz(joint, value);
                            b3Joint_WakeBodies(joint);
                        }, 0.0f, 10.0f, 0.5f, 1));
        controls.add(SampleControl.decimal("steering-damping", "Steering Damping", () -> steeringDamping[0],
                (Float value) -> {
                    steeringDamping[0] = value;
                    // Preserve the pinned sample's current callback, which updates suspension damping here.
                    b3WheelJoint_SetSuspensionDampingRatio(joint, suspensionDamping[0]);
                    b3Joint_WakeBodies(joint);
                }, 0.0f, 2.0f, 0.1f, 1));
        controls.add(SampleControl.decimal("steering-target", "Steering Degrees", () -> targetSteering[0],
                (Float value) -> {
                    targetSteering[0] = value;
                    b3WheelJoint_SetTargetSteeringAngle(joint, B3_DEG_TO_RAD * value);
                    b3Joint_WakeBodies(joint);
                }, -90.0f, 90.0f, 5.0f));
        controls.add(
                SampleControl.toggle("steering-limit", "Steering Limit", () -> steeringLimit[0],
                        (Boolean value) -> {
                            steeringLimit[0] = value;
                            b3WheelJoint_EnableSteeringLimit(joint, value);
                            b3Joint_WakeBodies(joint);
                        }));
        controls.add(SampleControl.decimal("steering-min", "Steering Min", () -> lowerSteering[0],
                (Float value) -> {
                    lowerSteering[0] = value;
                    b3WheelJoint_SetSteeringLimits(joint, B3_DEG_TO_RAD * lowerSteering[0],
                            B3_DEG_TO_RAD * upperSteering[0]);
                    b3Joint_WakeBodies(joint);
                }, -90.0f, 0.0f, 5.0f));
        controls.add(SampleControl.decimal("steering-max", "Steering Max", () -> upperSteering[0],
                (Float value) -> {
                    upperSteering[0] = value;
                    b3WheelJoint_SetSteeringLimits(joint, B3_DEG_TO_RAD * lowerSteering[0],
                            B3_DEG_TO_RAD * upperSteering[0]);
                    b3Joint_WakeBodies(joint);
                }, 0.0f, 90.0f, 5.0f));
        return new SampleScene("wheel-joint", world, body, null, controls);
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
