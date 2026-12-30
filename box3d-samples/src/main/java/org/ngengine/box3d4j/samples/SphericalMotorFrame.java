// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3ComputeQuatBetweenUnitVectors;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphericalJoint;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3Joint_WakeBodies;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetMotorVelocity;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3SphericalJointDef;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Spherical Motor Frame sample from Box3D.
 */
final class SphericalMotorFrame extends LiveSample {
    private b3BodyId baseId;
    private b3BodyId headId;
    private b3JointId jointId;
    private b3Vec3 motorVelocity = new b3Vec3(0.0f, 0.0f, 1.0f);
    private float baseSpeed = 0.0f;
    private float motorTorque = 1000.0f;

    static SampleScene create(WorldDebugHooks hooks) {
        return new SphericalMotorFrame(hooks).scene("spherical-motor-frame");
    }

    private SphericalMotorFrame(WorldDebugHooks hooks) {
        super(hooks);

        ground(20.0f);

        b3ShapeDef shapeDef = b3DefaultShapeDef();

        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_kinematicBody;
            bodyDef.rotation = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisY, b3Vec3_axisX);
            bodyDef.position = new b3Pos(0.0f, 2.0f, 0.0f);
            bodyDef.angularVelocity = new b3Vec3(0.0f, baseSpeed, 0.0f);
            baseId = b3CreateBody(world, bodyDef);

            b3BoxHull neck = b3MakeBoxHull(1.4f, 0.3f, 0.3f);
            b3CreateHullShape(baseId, shapeDef, neck.base);
        }

        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(0.0f, 4.0f, 0.0f);
            bodyDef.rotation = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisY, b3Vec3_axisX);
            bodyDef.gravityScale = 0.0f;
            headId = b3CreateBody(world, bodyDef);

            b3BoxHull head = b3MakeCubeHull(0.5f);
            b3CreateHullShape(headId, shapeDef, head.base);

            b3BoxHull nose = b3MakeOffsetBoxHull(0.1f, 0.1f, 0.25f, new b3Vec3(0.0f, 0.0f, 0.75f));
            b3CreateHullShape(headId, shapeDef, nose.base);
        }

        b3SphericalJointDef jointDef = b3DefaultSphericalJointDef();
        jointDef.base.bodyIdA = baseId;
        jointDef.base.bodyIdB = headId;
        jointDef.base.drawScale = 1.5f;
        jointDef.base.localFrameA.p = new b3Vec3(-2.0f, 0.0f, 0.0f);
        jointDef.enableMotor = true;
        jointDef.maxMotorTorque = motorTorque;
        jointDef.motorVelocity = motorVelocity;
        jointId = b3CreateSphericalJoint(world, jointDef);
        focus(headId);
        controls.add(SampleControl.decimal("baseSpeed", "Base speed", () -> baseSpeed, (Float value) -> {
            baseSpeed = value;
            b3Body_SetAngularVelocity(baseId, new b3Vec3(0, value, 0));
        }, -5, 5, 0.1f, 2));
        controls.add(SampleControl.decimal("motorTorque", "Max torque", () -> motorTorque, (Float value) -> {
            motorTorque = value;
            b3SphericalJoint_SetMaxMotorTorque(jointId, value);
            b3Joint_WakeBodies(jointId);
        }, 0, 1000, 10, 2));
        controls.add(SampleControl.decimal(
                "motorVelocity.x", "Velocity X", () -> (float) motorVelocity.x, (Float value) -> {
                    motorVelocity.x = value;
                    b3SphericalJoint_SetMotorVelocity(jointId, motorVelocity);
                    b3Joint_WakeBodies(jointId);
                }, -5, 5, 0.1f, 2));
        controls.add(SampleControl.decimal(
                "motorVelocity.y", "Velocity Y", () -> (float) motorVelocity.y, (Float value) -> {
                    motorVelocity.y = value;
                    b3SphericalJoint_SetMotorVelocity(jointId, motorVelocity);
                    b3Joint_WakeBodies(jointId);
                }, -5, 5, 0.1f, 2));
        controls.add(SampleControl.decimal(
                "motorVelocity.z", "Velocity Z", () -> (float) motorVelocity.z, (Float value) -> {
                    motorVelocity.z = value;
                    b3SphericalJoint_SetMotorVelocity(jointId, motorVelocity);
                    b3Joint_WakeBodies(jointId);
                }, -5, 5, 0.1f, 2));
    }
}
