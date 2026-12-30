// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3Body_SetAwake;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateDistanceJoint;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMotorJoint;
import static org.ngengine.box3d4j.B3.b3CreatePrismaticJoint;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateWeldJoint;
import static org.ngengine.box3d4j.B3.b3CreateWheelJoint;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultMotorJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWeldJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWheelJointDef;
import static org.ngengine.box3d4j.B3.b3DestroyJoint;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_nullBodyId;
import static org.ngengine.box3d4j.B3.b3_nullJointId;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3DistanceJointDef;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3MotorJointDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3PrismaticJointDef;
import org.ngengine.box3d4j.b3RevoluteJointDef;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3WeldJointDef;
import org.ngengine.box3d4j.b3WheelJointDef;

/**
 * Locked Joints sample from Box3D.
 */
final class LockedJoints extends LiveSample {
    private static final int CAPACITY = 7;
    private final b3BodyId[] bodyIds = new b3BodyId[CAPACITY];
    private final b3JointId[] lockIds = new b3JointId[CAPACITY];
    private int count;
    private int rotation;
    private boolean x = true;
    private boolean y = true;
    private boolean z = true;

    static SampleScene create(WorldDebugHooks hooks) {
        return new LockedJoints(hooks).scene("locked-joints");
    }

    private LockedJoints(WorldDebugHooks hooks) {
        super(hooks);

        ground(20.0f);

        b3BodyId groundId;
        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            groundId = b3CreateBody(world, bodyDef);
        }

        for (int i = 0; i < CAPACITY; ++i) {
            bodyIds[i] = b3_nullBodyId;
            lockIds[i] = b3_nullJointId;
        }

        b3Pos position = new b3Pos(-12.5f, 10.0f, 0.0f);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.enableSleep = false;

        b3BoxHull box = b3MakeBoxHull(1.0f, 1.0f, 0.5f);

        count = 0;

        float forceThreshold = 20000.0f;
        float torqueThreshold = 10000.0f;

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 1.0f;

        // distance joint
        {
            bodyDef.name = "distance";
            bodyDef.position = position;
            bodyDef.angularDamping = 0.5f;

            bodyIds[count] = b3CreateBody(world, bodyDef);
            b3CreateHullShape(bodyIds[count], shapeDef, box.base);

            float length = 2.0f;
            b3Pos pivot1 = new b3Pos(position.x, position.y + 1.0f + length, 0.0f);
            b3Pos pivot2 = new b3Pos(position.x, position.y + 1.0f, 0.0f);
            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.base.bodyIdA = groundId;
            jointDef.base.bodyIdB = bodyIds[count];
            jointDef.base.localFrameA.p = b3Body_GetLocalPoint(jointDef.base.bodyIdA, pivot1);
            jointDef.base.localFrameB.p = b3Body_GetLocalPoint(jointDef.base.bodyIdB, pivot2);
            jointDef.length = length;
            jointDef.base.forceThreshold = forceThreshold;
            jointDef.base.torqueThreshold = torqueThreshold;
            jointDef.base.collideConnected = true;
            jointDef.base.userData = count;
            b3CreateDistanceJoint(world, jointDef);
        }

        position.x += 5.0f;
        ++count;

        // motor joint
        {
            bodyDef.name = "motor";
            bodyDef.position = position;
            bodyIds[count] = b3CreateBody(world, bodyDef);
            b3CreateHullShape(bodyIds[count], shapeDef, box.base);

            b3MotorJointDef jointDef = b3DefaultMotorJointDef();
            jointDef.base.bodyIdA = groundId;
            jointDef.base.bodyIdB = bodyIds[count];
            jointDef.base.localFrameA.p = b3Body_GetLocalPoint(jointDef.base.bodyIdA, position);
            jointDef.maxSpringForce = 1000.0f;
            jointDef.maxSpringTorque = 20.0f;
            jointDef.base.forceThreshold = forceThreshold;
            jointDef.base.torqueThreshold = torqueThreshold;
            jointDef.base.collideConnected = true;
            jointDef.base.userData = count;
            b3CreateMotorJoint(world, jointDef);
        }

        position.x += 5.0f;
        ++count;

        // prismatic joint
        {
            bodyDef.name = "prismatic";
            bodyDef.position = position;
            bodyIds[count] = b3CreateBody(world, bodyDef);
            b3CreateHullShape(bodyIds[count], shapeDef, box.base);

            b3Pos pivot = new b3Pos(position.x - 1.0f, position.y, 0.0f);
            b3PrismaticJointDef jointDef = b3DefaultPrismaticJointDef();
            jointDef.base.bodyIdA = groundId;
            jointDef.base.bodyIdB = bodyIds[count];
            jointDef.base.localFrameA.p = b3Body_GetLocalPoint(jointDef.base.bodyIdA, pivot);
            jointDef.base.localFrameB.p = b3Body_GetLocalPoint(jointDef.base.bodyIdB, pivot);
            jointDef.base.forceThreshold = forceThreshold;
            jointDef.base.torqueThreshold = torqueThreshold;
            jointDef.base.collideConnected = true;
            jointDef.base.userData = count;
            b3CreatePrismaticJoint(world, jointDef);
        }

        position.x += 5.0f;
        ++count;

        // revolute joint
        {
            bodyDef.name = "revolute";
            bodyDef.position = position;
            bodyIds[count] = b3CreateBody(world, bodyDef);
            b3CreateHullShape(bodyIds[count], shapeDef, box.base);

            b3Pos pivot = new b3Pos(position.x - 1.0f, position.y, 0.0f);
            b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
            jointDef.base.bodyIdA = groundId;
            jointDef.base.bodyIdB = bodyIds[count];
            jointDef.base.localFrameA.p = b3Body_GetLocalPoint(jointDef.base.bodyIdA, pivot);
            jointDef.base.localFrameB.p = b3Body_GetLocalPoint(jointDef.base.bodyIdB, pivot);
            jointDef.base.forceThreshold = forceThreshold;
            jointDef.base.torqueThreshold = torqueThreshold;
            jointDef.base.collideConnected = true;
            jointDef.base.userData = count;
            b3CreateRevoluteJoint(world, jointDef);
        }

        position.x += 5.0f;
        ++count;

        // weld joint
        {
            bodyDef.name = "weld";
            bodyDef.position = position;
            bodyIds[count] = b3CreateBody(world, bodyDef);
            b3CreateHullShape(bodyIds[count], shapeDef, box.base);

            b3Pos pivot = new b3Pos(position.x - 1.0f, position.y, 0.0f);
            b3WeldJointDef jointDef = b3DefaultWeldJointDef();
            jointDef.base.bodyIdA = groundId;
            jointDef.base.bodyIdB = bodyIds[count];
            jointDef.base.localFrameA.p = b3Body_GetLocalPoint(jointDef.base.bodyIdA, pivot);
            jointDef.base.localFrameB.p = b3Body_GetLocalPoint(jointDef.base.bodyIdB, pivot);
            jointDef.angularHertz = 2.0f;
            jointDef.angularDampingRatio = 0.5f;
            jointDef.base.forceThreshold = forceThreshold;
            jointDef.base.torqueThreshold = torqueThreshold;
            jointDef.base.collideConnected = true;
            jointDef.base.userData = count;
            b3CreateWeldJoint(world, jointDef);
        }

        position.x += 5.0f;
        ++count;

        // wheel joint
        {
            bodyDef.name = "wheel";
            bodyDef.position = position;
            b3BodyId bodyId = b3CreateBody(world, bodyDef);
            b3CreateHullShape(bodyId, shapeDef, box.base);
            bodyIds[count] = bodyId;

            b3Pos pivot = new b3Pos(position.x - 1.0f, position.y, 0.0f);
            b3WheelJointDef jointDef = b3DefaultWheelJointDef();
            jointDef.base.bodyIdA = groundId;
            jointDef.base.bodyIdB = bodyId;
            jointDef.base.localFrameA.p = b3Body_GetLocalPoint(jointDef.base.bodyIdA, pivot);
            jointDef.base.localFrameB.p = b3Body_GetLocalPoint(jointDef.base.bodyIdB, pivot);
            jointDef.suspensionHertz = 1.0f;
            jointDef.suspensionDampingRatio = 0.7f;
            jointDef.lowerSuspensionLimit = -1.0f;
            jointDef.upperSuspensionLimit = 1.0f;
            jointDef.enableSuspensionLimit = true;
            jointDef.enableSpinMotor = true;
            jointDef.maxSpinTorque = 10.0f;
            jointDef.spinSpeed = 1.0f;
            jointDef.base.forceThreshold = forceThreshold;
            jointDef.base.torqueThreshold = torqueThreshold;
            jointDef.base.collideConnected = true;
            jointDef.base.userData = count;
            b3CreateWheelJoint(world, jointDef);
        }

        position.x += 5.0f;
        ++count;

        applyLocks();
        focus(bodyIds[0]);
        controls.add(SampleControl.toggle("x", "Lock X", () -> x, (Boolean value) -> {
            x = value;
            applyLocks();
        }));
        controls.add(SampleControl.toggle("y", "Lock Y", () -> y, (Boolean value) -> {
            y = value;
            applyLocks();
        }));
        controls.add(SampleControl.toggle("z", "Lock Z", () -> z, (Boolean value) -> {
            z = value;
            applyLocks();
        }));
        controls.add(SampleControl.choice("rotation", "Rotation",
                new String[] {"Free", "Spin X", "Spin Y", "Spin Z", "Fixed"}, () -> rotation, (int value) -> {
                    rotation = value;
                    applyLocks();
                }));
    }

    private void applyLocks() {
        for (int i = 0; i < count; ++i) {
            if (lockIds[i].index1 != 0) {
                b3DestroyJoint(lockIds[i], true);
            }

            lockIds[i] = lock(bodyIds[i], x, y, z, rotation);
            b3Body_SetAwake(bodyIds[i], true);
        }
    }
}
