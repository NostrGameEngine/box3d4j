package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_SetAwake;
import static org.ngengine.box3d4j.B3.b3ComputeQuatBetweenUnitVectors;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateParallelJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWave;
import static org.ngengine.box3d4j.B3.b3CreateWheelJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultParallelJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWheelJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetMaxSteeringTorque;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSpinMotorSpeed;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSteeringDampingRatio;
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
import org.ngengine.box3d4j.b3HeightFieldData;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3ParallelJointDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WheelJointDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct vehicle setup and renderer-neutral controls port of Joints / Driving.
 */
public final class Driving {
    private Driving() {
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

        float[] spinSpeed = { 30.0f };
        float[] maxSpinTorque = { 5.0f };
        float[] suspensionHertz = { 4.0f };
        float[] suspensionDamping = { 0.7f };
        float[] lowerTranslation = { -0.2f };
        float[] upperTranslation = { 0.2f };
        float[] steeringHertz = { 10.0f };
        float[] steeringDamping = { 0.7f };
        float[] lowerSteering = { -45.0f };
        float[] upperSteering = { 45.0f };
        float[] maxSteeringTorque = { 5.0f };
        float[] throttle = { 0.0f };
        float[] steering = { 0.0f };

        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.position = new b3Pos(-20.0f, 0.0f, -20.0f);
        b3BodyId ground = b3CreateBody(world, groundDef);
        b3HeightFieldData heightField = b3CreateWave(50, 50,
                new b3Vec3(4.0f, 2.0f, 4.0f), 0.02f, 0.04f, false);
        b3CreateHeightFieldShape(ground, b3DefaultShapeDef(), heightField);
        b3DestroyHeightField(heightField);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        bodyDef.position = new b3Pos(0.0f, 2.5f, 0.0f);
        bodyDef.type = b3_dynamicBody;
        b3BodyId chassis = b3CreateBody(world, bodyDef);
        shapeDef.density = 0.5f;
        b3CreateHullShape(chassis, shapeDef, b3MakeBoxHull(2.0f, 0.5f, 1.0f).base);

        b3ParallelJointDef parallel = b3DefaultParallelJointDef();
        parallel.base.bodyIdA = ground;
        parallel.base.bodyIdB = chassis;
        parallel.base.localFrameA.q = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisY);
        parallel.base.localFrameB.q = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisY);
        parallel.base.drawScale = 2.0f;
        parallel.base.collideConnected = true;
        parallel.hertz = 0.5f;
        parallel.dampingRatio = 1.0f;
        b3CreateParallelJoint(world, parallel);

        shapeDef.density = 2.0f;
        shapeDef.baseMaterial.friction = 3.0f;
        bodyDef.type = b3_dynamicBody;
        bodyDef.allowFastRotation = true;
        bodyDef.rotation = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisY, b3Vec3_axisZ);
        b3WheelJointDef wheelDef = b3DefaultWheelJointDef();
        wheelDef.base.bodyIdA = chassis;
        wheelDef.base.localFrameA.q = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisX, b3Vec3_axisY);
        wheelDef.base.localFrameB.q = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisY);
        wheelDef.enableSuspensionLimit = true;
        wheelDef.lowerSuspensionLimit = lowerTranslation[0];
        wheelDef.upperSuspensionLimit = upperTranslation[0];
        wheelDef.enableSuspensionSpring = true;
        wheelDef.suspensionHertz = suspensionHertz[0];
        wheelDef.suspensionDampingRatio = suspensionDamping[0];
        wheelDef.enableSpinMotor = true;
        wheelDef.maxSpinTorque = maxSpinTorque[0];
        wheelDef.enableSteering = true;
        wheelDef.steeringHertz = steeringHertz[0];
        wheelDef.steeringDampingRatio = steeringDamping[0];
        wheelDef.targetSteeringAngle = 0.0f;
        wheelDef.maxSteeringTorque = maxSteeringTorque[0];
        wheelDef.enableSteeringLimit = true;
        wheelDef.lowerSteeringLimit = B3_DEG_TO_RAD * lowerSteering[0];
        wheelDef.upperSteeringLimit = B3_DEG_TO_RAD * upperSteering[0];
        b3Sphere sphere = new b3Sphere(new b3Vec3(), 0.4f);

        b3JointId[] wheels = new b3JointId[4];
        bodyDef.position = new b3Pos(1.5f, 2.0f, 0.8f);
        b3BodyId wheel = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(wheel, shapeDef, sphere);
        wheelDef.base.bodyIdB = wheel;
        wheelDef.base.localFrameA.p = new b3Vec3(1.5f, -0.5f, 0.8f);
        wheelDef.enableSteering = true;
        wheelDef.enableSpinMotor = false;
        wheels[0] = b3CreateWheelJoint(world, wheelDef);

        bodyDef.position = new b3Pos(1.5f, 2.0f, -0.8f);
        wheel = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(wheel, shapeDef, sphere);
        wheelDef.base.bodyIdB = wheel;
        wheelDef.base.localFrameA.p = new b3Vec3(1.5f, -0.5f, -0.8f);
        wheels[1] = b3CreateWheelJoint(world, wheelDef);

        bodyDef.position = new b3Pos(-1.5f, 2.0f, 0.8f);
        wheel = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(wheel, shapeDef, sphere);
        wheelDef.base.bodyIdB = wheel;
        wheelDef.base.localFrameA.p = new b3Vec3(-1.5f, -0.5f, 0.8f);
        wheelDef.enableSteering = false;
        wheelDef.enableSpinMotor = true;
        wheels[2] = b3CreateWheelJoint(world, wheelDef);

        bodyDef.position = new b3Pos(-1.5f, 2.0f, -0.8f);
        wheel = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(wheel, shapeDef, sphere);
        wheelDef.base.bodyIdB = wheel;
        wheelDef.base.localFrameA.p = new b3Vec3(-1.5f, -0.5f, -0.8f);
        wheels[3] = b3CreateWheelJoint(world, wheelDef);

        List<SampleControl> controls = new ArrayList<>();
        controls.add(SampleControl.decimal("suspension-min", "Suspension Min", () -> lowerTranslation[0],
                (Float value) -> {
                    lowerTranslation[0] = Math.min(value, upperTranslation[0]);
                    setSuspensionLimits(wheels, lowerTranslation[0], upperTranslation[0]);
                }, -10.0f, 10.0f, 0.1f, 1));
        controls.add(SampleControl.decimal("suspension-max", "Suspension Max", () -> upperTranslation[0],
                (Float value) -> {
                    upperTranslation[0] = Math.max(value, lowerTranslation[0]);
                    setSuspensionLimits(wheels, lowerTranslation[0], upperTranslation[0]);
                }, -10.0f, 10.0f, 0.1f, 1));
        controls.add(SampleControl.decimal("suspension-hertz", "Suspension Hertz", () -> suspensionHertz[0],
                (Float value) -> {
                    suspensionHertz[0] = value;
                    for (b3JointId id : wheels) {
                        b3WheelJoint_SetSuspensionHertz(id, value);
                    }
                }, 0.0f, 10.0f, 0.1f, 1));
        controls.add(SampleControl.decimal("suspension-damping", "Suspension Damping",
                () -> suspensionDamping[0], (Float value) -> {
                    suspensionDamping[0] = value;
                    for (b3JointId id : wheels) {
                        b3WheelJoint_SetSuspensionDampingRatio(id, value);
                    }
                }, 0.0f, 2.0f, 0.1f, 1));
        controls.add(SampleControl.decimal("motor-torque", "Max Torque", () -> maxSpinTorque[0],
                (Float value) -> maxSpinTorque[0] = value, 0.0f, 100.0f, 5.0f));
        controls.add(SampleControl.decimal("motor-speed", "Speed", () -> spinSpeed[0],
                (Float value) -> spinSpeed[0] = value, 0.0f, 100.0f, 5.0f));
        controls.add(
                SampleControl.decimal("steering-hertz", "Steering Hertz", () -> steeringHertz[0],
                        (Float value) -> {
                            steeringHertz[0] = value;
                            b3WheelJoint_SetSteeringHertz(wheels[0], value);
                            b3WheelJoint_SetSteeringHertz(wheels[1], value);
                        }, 0.0f, 10.0f, 0.1f, 1));
        controls.add(SampleControl.decimal("steering-damping", "Steering Damping", () -> steeringDamping[0],
                (Float value) -> {
                    steeringDamping[0] = value;
                    b3WheelJoint_SetSteeringDampingRatio(wheels[0], value);
                    b3WheelJoint_SetSteeringDampingRatio(wheels[1], value);
                }, 0.0f, 2.0f, 0.1f, 1));
        controls.add(SampleControl.decimal("steering-torque", "Steering Torque", () -> maxSteeringTorque[0],
                (Float value) -> {
                    maxSteeringTorque[0] = value;
                    b3WheelJoint_SetMaxSteeringTorque(wheels[0], value);
                    b3WheelJoint_SetMaxSteeringTorque(wheels[1], value);
                }, 0.0f, 20.0f, 0.5f, 1));
        controls.add(SampleControl.decimal("steering-min", "Steering Min", () -> lowerSteering[0],
                (Float value) -> {
                    lowerSteering[0] = value;
                    setSteeringLimits(wheels, lowerSteering[0], upperSteering[0]);
                }, -90.0f, 0.0f, 5.0f));
        controls.add(SampleControl.decimal("steering-max", "Steering Max", () -> upperSteering[0],
                (Float value) -> {
                    upperSteering[0] = value;
                    setSteeringLimits(wheels, lowerSteering[0], upperSteering[0]);
                }, 0.0f, 90.0f, 5.0f));
        controls.add(SampleControl.decimal("throttle", "Throttle", () -> throttle[0],
                (Float value) -> throttle[0] = value, -1.0f, 1.0f, 0.25f, 2));
        controls.add(SampleControl.decimal("steering", "Steering", () -> steering[0],
                (Float value) -> steering[0] = value, -1.0f, 1.0f, 0.25f, 2));

        SampleScene.StepHook beforeStep = (float timeStep) -> {
            float targetAngle = 0.25f * B3_PI * steering[0];
            b3WheelJoint_SetTargetSteeringAngle(wheels[0], targetAngle);
            b3WheelJoint_SetTargetSteeringAngle(wheels[1], targetAngle);
            b3WheelJoint_SetSpinMotorSpeed(wheels[2], -spinSpeed[0] * throttle[0]);
            b3WheelJoint_SetSpinMotorSpeed(wheels[3], -spinSpeed[0] * throttle[0]);
            if (throttle[0] != 0.0f || steering[0] != 0.0f) {
                b3Body_SetAwake(chassis, true);
            }
        };
        SampleOverlay overlay = SampleOverlaySupport.axes(
                new b3WorldTransform(new b3Pos(0.0f, 0.05f, 0.0f), b3Quat_identity), 2.0f);
        return new SampleScene("driving", world, chassis, beforeStep, null, controls,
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

    private static void setSuspensionLimits(b3JointId[] wheels, float lower, float upper) {
        for (b3JointId id : wheels) {
            b3WheelJoint_SetSuspensionLimits(id, lower, upper);
        }
    }

    private static void setSteeringLimits(b3JointId[] wheels, float lower, float upper) {
        b3WheelJoint_SetSteeringLimits(wheels[0], B3_DEG_TO_RAD * lower, B3_DEG_TO_RAD * upper);
        b3WheelJoint_SetSteeringLimits(wheels[1], B3_DEG_TO_RAD * lower, B3_DEG_TO_RAD * upper);
    }
}
