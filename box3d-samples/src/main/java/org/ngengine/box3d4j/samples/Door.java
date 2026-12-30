package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.b3Body_ApplyLinearImpulse;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldPoint;
import static org.ngengine.box3d4j.B3.b3ComputeQuatBetweenUnitVectors;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyJoint;
import static org.ngengine.box3d4j.B3.b3Joint_IsValid;
import static org.ngengine.box3d4j.B3.b3Joint_SetConstraintTuning;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableLimit;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3_colorDarkKhaki;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_nullJointId;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3RevoluteJointDef;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup and controls port of Joints / Door.
 */
public final class Door {
    private Door() {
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
        b3BodyId ground = addGround(world, 20.0f);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 1.5f, 0.0f);
        bodyDef.gravityScale = 2.0f;
        b3BodyId door = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 1000.0f;
        b3CreateHullShape(door, shapeDef, b3MakeBoxHull(0.75f, 1.5f, 0.1f).base);

        float[] magnitude = { 50000.0f };
        boolean[] twoJoints = { true };
        boolean[] enableLimit = { true };
        float[] constraintHertz = { 120.0f };
        float[] constraintDamping = { 0.0f };
        b3JointId[] joints = { b3_nullJointId, b3_nullJointId };
        createJoints(world, ground, door, joints, twoJoints[0], constraintHertz[0], constraintDamping[0]);

        List<SampleControl> controls = List.of(
                SampleControl.action("impulse", "Impulse", () -> {
                    b3Pos point = b3Body_GetWorldPoint(door, new b3Vec3(0.75f, 0.0f, 0.0f));
                    b3Body_ApplyLinearImpulse(door, new b3Vec3(0.0f, 0.0f, -magnitude[0]), point, true);
                }),
                SampleControl.decimal("magnitude", "Magnitude", () -> magnitude[0],
                        (Float value) -> magnitude[0] = value, 1000.0f, 100000.0f, 1000.0f),
                SampleControl.toggle("limit", "Limit", () -> enableLimit[0], (Boolean value) -> {
                    enableLimit[0] = value;
                    b3RevoluteJoint_EnableLimit(joints[0], value);
                    if (b3Joint_IsValid(joints[1])) {
                        b3RevoluteJoint_EnableLimit(joints[1], value);
                    }
                }),
                SampleControl.toggle("two-joints", "Two joints", () -> twoJoints[0], (Boolean value) -> {
                    twoJoints[0] = value;
                    createJoints(world, ground, door, joints, value,
                            constraintHertz[0], constraintDamping[0]);
                    if (!enableLimit[0]) {
                        b3RevoluteJoint_EnableLimit(joints[0], false);
                        if (b3Joint_IsValid(joints[1])) {
                            b3RevoluteJoint_EnableLimit(joints[1], false);
                        }
                    }
                }),
                SampleControl.decimal("hertz", "Hertz", () -> constraintHertz[0], (Float value) -> {
                    constraintHertz[0] = value;
                    tune(joints, value, constraintDamping[0]);
                }, 15.0f, 240.0f, 15.0f),
                SampleControl.decimal("damping", "Damping", () -> constraintDamping[0], (Float value) -> {
                    constraintDamping[0] = value;
                    tune(joints, constraintHertz[0], value);
                }, 0.0f, 10.0f, 0.1f, 1));
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> sink.point(
                b3Body_GetWorldPoint(door, new b3Vec3(0.75f, 0.0f, 0.0f)),
                10.0f, b3_colorDarkKhaki);
        return new SampleScene("door", world, door, null, null, controls,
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

    private static void createJoints(b3WorldId world, b3BodyId ground, b3BodyId door,
            b3JointId[] joints, boolean twoJoints,
            float constraintHertz, float constraintDamping) {
        for (int i = 0; i < joints.length; ++i) {
            if (b3Joint_IsValid(joints[i])) {
                b3DestroyJoint(joints[i], false);
            }
            joints[i] = b3_nullJointId;
        }
        b3Quat axisQuat = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisY);
        joints[0] = createJoint(world, ground, door, axisQuat,
                new b3Vec3(-0.75f, 1.0f, 0.0f), new b3Vec3(-0.75f, -1.5f, 0.0f),
                constraintHertz, constraintDamping);
        if (twoJoints) {
            joints[1] = createJoint(world, ground, door, axisQuat,
                    new b3Vec3(-0.75f, 4.0f, 0.0f), new b3Vec3(-0.75f, 1.5f, 0.0f),
                    constraintHertz, constraintDamping);
        }
    }

    private static b3JointId createJoint(b3WorldId world, b3BodyId ground, b3BodyId door,
            b3Quat axisQuat, b3Vec3 frameA, b3Vec3 frameB,
            float constraintHertz, float constraintDamping) {
        b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
        jointDef.base.bodyIdA = ground;
        jointDef.base.bodyIdB = door;
        jointDef.base.localFrameA.p = frameA;
        jointDef.base.localFrameA.q = axisQuat;
        jointDef.base.localFrameB.p = frameB;
        jointDef.base.localFrameB.q = axisQuat;
        jointDef.base.constraintHertz = constraintHertz;
        jointDef.base.constraintDampingRatio = constraintDamping;
        jointDef.enableLimit = true;
        jointDef.lowerAngle = B3_DEG_TO_RAD * -90.0f;
        jointDef.upperAngle = B3_DEG_TO_RAD * 90.0f;
        jointDef.enableSpring = true;
        jointDef.hertz = 1.0f;
        jointDef.dampingRatio = 0.5f;
        jointDef.enableMotor = false;
        jointDef.maxMotorTorque = 100.0f;
        jointDef.motorSpeed = 0.0f;
        jointDef.base.drawScale = 2.0f;
        return b3CreateRevoluteJoint(world, jointDef);
    }

    private static void tune(b3JointId[] joints, float hertz, float damping) {
        b3Joint_SetConstraintTuning(joints[0], hertz, damping);
        if (b3Joint_IsValid(joints[1])) {
            b3Joint_SetConstraintTuning(joints[1], hertz, damping);
        }
    }

    private static b3BodyId addGround(b3WorldId world, float extent) {
        b3BodyDef def = b3DefaultBodyDef();
        def.name = "ground";
        def.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, def);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
        return ground;
    }
}
