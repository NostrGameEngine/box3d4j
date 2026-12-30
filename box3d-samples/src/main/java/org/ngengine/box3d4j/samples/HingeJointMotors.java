// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3ComputeQuatBetweenUnitVectors;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3Joint_WakeBodies;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_SetGravity;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_nullBodyId;
import static org.ngengine.box3d4j.B3.b3_nullJointId;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3RevoluteJointDef;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Hinge Joint Motors sample from Box3D.
 */
final class HingeJointMotors extends LiveSample {
    private static final int MAX_COUNT = 10;
    private b3BodyId groundId;
    private final b3BodyId[] bodyIds = new b3BodyId[MAX_COUNT];
    private final b3JointId[] jointIds = new b3JointId[MAX_COUNT];
    private int count;
    private float motorSpeed;
    private float motorTorque;

    static SampleScene create(WorldDebugHooks hooks) {
        return new HingeJointMotors(hooks).scene("hinge-joint-motors", 1.0f / 60, 16);
    }

    private HingeJointMotors(WorldDebugHooks hooks) {
        super(hooks);

        b3World_SetGravity(world, b3Vec3_zero);

        count = 5;
        motorSpeed = 1.0f;
        motorTorque = 1000000.0f;

        for (int i = 0; i < MAX_COUNT; ++i) {
            bodyIds[i] = b3_nullBodyId;
            jointIds[i] = b3_nullJointId;
        }

        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(0.0f, 1.0f, 0.0f);
            groundId = b3CreateBody(world, bodyDef);

            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3BoxHull box = b3MakeBoxHull(1.0f, 1.0f, 1.0f);
            b3CreateHullShape(groundId, shapeDef, box.base);
        }

        createChain();
        controls.add(SampleControl.decimal("count", "Count", () -> (float) count, (Float value) -> {
            count = value.intValue();
            createChain();
        }, 1, 10, 1, 0));
        controls.add(SampleControl.decimal("motorSpeed", "Speed", () -> motorSpeed, (Float value) -> {
            motorSpeed = value;
            for (int i = 0; i < count; i++) {
                b3RevoluteJoint_SetMotorSpeed(jointIds[i], value);
                b3Joint_WakeBodies(jointIds[i]);
            }
        }, -10, 10, 0.5f, 2));
        controls.add(SampleControl.decimal("motorTorque", "Torque", () -> motorTorque, (Float value) -> {
            motorTorque = value;
            for (int i = 0; i < count; i++) {
                b3RevoluteJoint_SetMaxMotorTorque(jointIds[i], value);
                b3Joint_WakeBodies(jointIds[i]);
            }
        }, 0, 1000000, 1000, 0));
        controls.add(SampleControl.action("reset", "Reset", this::createChain));
    }

    private void createChain() {
        for (int i = 0; i < MAX_COUNT; ++i) {
            if (b3Body_IsValid(bodyIds[i])) {
                b3DestroyBody(bodyIds[i]);
                bodyIds[i] = b3_nullBodyId;
            }
            jointIds[i] = b3_nullJointId;
        }

        b3Quat axisQuat = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisX);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;

        b3ShapeDef shapeDef = b3DefaultShapeDef();

        float ex = 1.0f;
        float ey = 1.0f;
        float ez = 1.0f;
        float x = 0.0f;
        float y = 1.0f;
        float z = 0.0f;

        b3BodyId prevId = groundId;

        for (int i = 0; i < count; ++i) {
            x += 2.0f * ex;
            z += ez;

            b3Vec3 anchorA = new b3Vec3(ex, 0.0f, ez);

            ez *= 1.5f;
            z += ez;

            bodyDef.position = new b3Pos(x, y, z);
            bodyIds[i] = b3CreateBody(world, bodyDef);

            // PEEL assigns mass i + 1
            shapeDef.density = 100.0f * (i + 1.0f) / (8.0f * ex * ey * ez);
            b3BoxHull box = b3MakeBoxHull(ex, ey, ez);
            b3CreateHullShape(bodyIds[i], shapeDef, box.base);

            b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
            jointDef.base.bodyIdA = prevId;
            jointDef.base.bodyIdB = bodyIds[i];
            jointDef.base.localFrameA.p = anchorA;
            jointDef.base.localFrameA.q = axisQuat;
            jointDef.base.localFrameB.p = new b3Vec3(-ex, 0.0f, -ez);
            jointDef.base.localFrameB.q = axisQuat;
            jointDef.base.drawScale = 2.0f;

            // Make it stiffer. Internally this is clamped to maintain stability. By using 16 sub-steps at
            // 60Hz this is not clamped. The clamping rule is: final_hz = min(hz, 0.25 * subStepCount /
            // timeStep)
            //          = min(240, 0.25 * 16 / (1/60))
            //          = min(240, 240)
            //          = 240
            jointDef.base.constraintHertz = 240.0f;

            jointDef.enableMotor = true;
            jointDef.maxMotorTorque = motorTorque;
            jointDef.motorSpeed = motorSpeed;
            jointIds[i] = b3CreateRevoluteJoint(world, jointDef);

            prevId = bodyIds[i];
        }
        focus(bodyIds[0]);
    }
}
