// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Body_ApplyForceToCenter;
import static org.ngengine.box3d4j.B3.b3Body_ApplyTorque;
import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetMass;
import static org.ngengine.box3d4j.B3.b3Body_GetMassData;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_SetFixedRotation;
import static org.ngengine.box3d4j.B3.b3Body_SetMassData;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateDistanceJoint;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMotionLockJoint;
import static org.ngengine.box3d4j.B3.b3CreateMotorJoint;
import static org.ngengine.box3d4j.B3.b3CreateParallelJoint;
import static org.ngengine.box3d4j.B3.b3CreatePrismaticJoint;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateSphericalJoint;
import static org.ngengine.box3d4j.B3.b3CreateWeldJoint;
import static org.ngengine.box3d4j.B3.b3CreateWheelJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultMotionLockJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultMotorJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultParallelJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWeldJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWheelJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_EnableLimit;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3IsValidVec3;
import static org.ngengine.box3d4j.B3.b3Joint_GetConstraintForce;
import static org.ngengine.box3d4j.B3.b3Joint_GetConstraintTorque;
import static org.ngengine.box3d4j.B3.b3Joint_GetLinearSeparation;
import static org.ngengine.box3d4j.B3.b3Joint_SetForceThreshold;
import static org.ngengine.box3d4j.B3.b3Joint_SetTorqueThreshold;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MotionLockJoint_EnableLinearLock;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetAngularHertz;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetLinearHertz;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetMaxSpringForce;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetMaxSpringTorque;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetMaxVelocityForce;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetMaxVelocityTorque;
import static org.ngengine.box3d4j.B3.b3MulSM;
import static org.ngengine.box3d4j.B3.b3Neg;
import static org.ngengine.box3d4j.B3.b3ParallelJoint_SetMaxTorque;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_GetAngle;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetSteeringAngle;
import static org.ngengine.box3d4j.B3.b3World_GetJointEvents;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_motionLockJoint;
import static org.ngengine.box3d4j.B3.b3_nullJointId;
import static org.ngengine.box3d4j.B3.b3_prismaticJoint;
import static org.ngengine.box3d4j.B3.b3_revoluteJoint;
import static org.ngengine.box3d4j.B3.b3_sphericalJoint;
import static org.ngengine.box3d4j.B3.b3_weldJoint;
import static org.ngengine.box3d4j.B3.b3_wheelJoint;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Force and torque, spring direction and constraint release cases from test_joint.c.
 */
final class JointLoadTest {
    private static final b3Vec3 LOCK_ORIGIN = new b3Vec3(1, 4, -2);
    private static final class JointFixture {
        private b3WorldId worldId;
        private b3BodyId groundId;
        private b3BodyId bodyId;
    }

    private static final class MotionLockScene {
        private b3WorldId worldId;
        private b3BodyId groundId;
        private b3BodyId bodyId;
        private b3JointId jointId;
    }

    private static final int MOTOR_SPRING_FORCE = 0;
    private static final int MOTOR_LINEAR_HERTZ = 1;
    private static final int MOTOR_VELOCITY_FORCE = 2;
    private static final int MOTOR_SPRING_TORQUE = 3;
    private static final int MOTOR_ANGULAR_HERTZ = 4;
    private static final int MOTOR_VELOCITY_TORQUE = 5;
    private static final int DISTANCE_HERTZ = 6;
    private static final int DISTANCE_LIMIT = 7;
    private static final int PARALLEL_TORQUE = 8;
    private static final int RELEASE_CASE_COUNT = 9;

    @Test
    void testConstraintForceAndTorque() {
        int[] offsetTypes = {
                b3_motionLockJoint,
                b3_prismaticJoint,
                b3_revoluteJoint,
                b3_weldJoint,
                b3_wheelJoint,
        };

        for (int i = 0; i < (int) (offsetTypes.length); ++i) {
            checkHeldWeight(offsetTypes[i], 0.0f);
            checkHeldWeight(offsetTypes[i], 0.5f);
        }

        // A ball joint cannot hold a moment, so its anchor sits at the center of mass
        checkHeldWeight(b3_sphericalJoint, 0.0f);
    }

    @Test
    void testJointReleasesLoad() {
        for (int releaseCase = 0; releaseCase < RELEASE_CASE_COUNT; ++releaseCase) {
            JointFixture f = createJointFixture();
            b3JointId jointId = createReleaseJoint(f, releaseCase);

            boolean angular = releaseCase == MOTOR_SPRING_TORQUE || releaseCase == MOTOR_ANGULAR_HERTZ
                    || releaseCase == MOTOR_VELOCITY_TORQUE || releaseCase == PARALLEL_TORQUE;

            // Unit cube, so 1 kg and 1/6 kg m^2
            b3Vec3 force = angular ? b3Vec3_zero : new b3Vec3(0.0f, -10.0f, 0.0f);
            b3Vec3 torque = angular ? new b3Vec3(1.0f, 0.0f, 0.0f) : b3Vec3_zero;

            for (int i = 0; i < 120; ++i) {
                if (i == 60) {
                    b3Vec3 v = b3Body_GetLinearVelocity(f.bodyId);
                    b3Vec3 w = b3Body_GetAngularVelocity(f.bodyId);
                    assertTrue(b3Length(v) < 0.1f && b3Length(w) < 0.1f);
                    releaseJoint(jointId, releaseCase);
                }

                b3Body_ApplyForceToCenter(f.bodyId, force, true);
                b3Body_ApplyTorque(f.bodyId, torque, true);
                b3World_Step(f.worldId, 1.0f / 60.0f, 4);
            }

            // Free motion after one second is 10 m/s and 6 rad/s
            if (angular) {
                b3Vec3 w = b3Body_GetAngularVelocity(f.bodyId);
                assertTrue(w.x > 5.0f);
            } else {
                b3Vec3 v = b3Body_GetLinearVelocity(f.bodyId);
                assertTrue(v.y < -9.0f);
            }

            b3DestroyWorld(f.worldId);
        }
    }

    @Test
    void testKinematicJointFan() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.workerCount = 8;
        b3WorldId worldId = b3CreateWorld(worldDef);

        b3Vec3 anchorVelocity = new b3Vec3(1.0f, 0.0f, 0.0f);
        b3BodyDef anchorDef = b3DefaultBodyDef();
        anchorDef.type = b3_kinematicBody;
        anchorDef.linearVelocity = anchorVelocity;
        b3BodyId anchorId = b3CreateBody(worldId, anchorDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3Sphere sphere = new b3Sphere(b3Vec3_zero, 0.25f);

        final int JOINT_TYPE_COUNT = 4;
        final int BODY_COUNT = 128;

        for (int i = 0; i < BODY_COUNT; ++i) {
            // Spaced so the spheres never touch, only joints
            b3Vec3 p = new b3Vec3((float) (i % 16), 2.0f + (float) (i / 16), 0.0f);

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(p.x, p.y, p.z);
            b3BodyId bodyId = b3CreateBody(worldId, bodyDef);
            b3CreateSphereShape(bodyId, shapeDef, sphere);

            switch (i % JOINT_TYPE_COUNT) {
                case 0: {
                    b3MotorJointDef def = b3DefaultMotorJointDef();
                    def.base.bodyIdA = anchorId;
                    def.base.bodyIdB = bodyId;
                    def.base.localFrameA.p = p;
                    def.linearHertz = 4.0f;
                    def.linearDampingRatio = 0.7f;
                    def.maxSpringForce = 1000.0f;
                    def.maxVelocityForce = 100.0f;
                    b3CreateMotorJoint(worldId, def);
                } break;

                case 1: {
                    b3SphericalJointDef def = b3DefaultSphericalJointDef();
                    def.base.bodyIdA = anchorId;
                    def.base.bodyIdB = bodyId;
                    def.base.localFrameA.p = p;
                    b3CreateSphericalJoint(worldId, def);
                } break;

                case 2: {
                    b3WeldJointDef def = b3DefaultWeldJointDef();
                    def.base.bodyIdA = anchorId;
                    def.base.bodyIdB = bodyId;
                    def.base.localFrameA.p = p;
                    b3CreateWeldJoint(worldId, def);
                } break;

                default: {
                    b3DistanceJointDef def = b3DefaultDistanceJointDef();
                    def.base.bodyIdA = anchorId;
                    def.base.bodyIdB = bodyId;
                    def.base.localFrameA.p = p;
                    def.length = 0.5f;
                    def.enableSpring = true;
                    def.hertz = 2.0f;
                    def.dampingRatio = 0.5f;
                    b3CreateDistanceJoint(worldId, def);
                } break;
            }
        }

        for (int i = 0; i < 20; ++i) {
            b3World_Step(worldId, 1.0f / 60.0f, 4);
        }

        b3Vec3 v = b3Body_GetLinearVelocity(anchorId);
        b3Vec3 w = b3Body_GetAngularVelocity(anchorId);
        assertTrue(v.x == anchorVelocity.x && v.y == anchorVelocity.y && v.z == anchorVelocity.z);
        assertTrue(w.x == 0.0f && w.y == 0.0f && w.z == 0.0f);

        b3DestroyWorld(worldId);
    }

    @Test
    void testMotionLockJointCoupled() {
        b3MotionLockJointDef def = b3DefaultMotionLockJointDef();
        def.lockLinearX = true;
        def.lockLinearY = true;
        def.lockLinearZ = true;

        MotionLockScene s = createMotionLockScene(def, new b3Vec3(0.5f, 0.0f, 0.5f));
        stepScene(s.worldId, 120);

        assertTrue(b3Joint_GetLinearSeparation(s.jointId) < 0.01f);
        assertTrue(b3IsValidVec3(b3Body_GetLinearVelocity(s.bodyId)));

        b3MotionLockJoint_EnableLinearLock(s.jointId, 1, false);
        stepScene(s.worldId, 60);
        assertTrue(b3Joint_GetLinearSeparation(s.jointId) < 0.01f);

        b3DestroyWorld(s.worldId);
    }

    @Test
    void testMotionLockJointFar() {
        assertTrue(runFarMotionLock(b3Vec3_zero, false) < 1.0e-3f);
        assertTrue(runFarMotionLock(new b3Vec3(0.5f, 0.5f, 0.5f), true) < 1.0e-3f);
    }

    @Test
    void testMotionLockJointPlatform() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3(0.0f, -20.0f, 0.0f);
        b3WorldId worldId = b3CreateWorld(worldDef);

        b3BodyDef groundDef = b3DefaultBodyDef();
        b3BodyId groundId = b3CreateBody(worldId, groundDef);

        b3BodyDef platformDef = b3DefaultBodyDef();
        platformDef.type = b3_dynamicBody;
        platformDef.enableSleep = false;
        b3BodyId platformId = b3CreateBody(worldId, platformDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BoxHull box = b3MakeBoxHull(2.0f, 0.05f, 0.5f);
        b3CreateHullShape(platformId, shapeDef, box.base);

        b3MassData massData = b3Body_GetMassData(platformId);
        massData.inertia = b3MulSM(1.0f / massData.mass, massData.inertia);
        massData.mass = 1.0f;
        b3Body_SetMassData(platformId, massData);

        b3MotionLockJointDef lockDef = b3DefaultMotionLockJointDef();
        lockDef.base.bodyIdA = groundId;
        lockDef.base.bodyIdB = platformId;
        lockDef.lockLinearX = true;
        lockDef.lockLinearY = true;
        lockDef.lockLinearZ = true;
        lockDef.lockAngularXY = true;
        b3CreateMotionLockJoint(worldId, lockDef);

        b3BodyDef sphereDef = b3DefaultBodyDef();
        sphereDef.type = b3_dynamicBody;
        sphereDef.position = new b3Pos(0.0f, 0.65f, 0.0f);
        sphereDef.enableSleep = false;
        b3BodyId sphereId = b3CreateBody(worldId, sphereDef);

        b3Sphere sphere = new b3Sphere(b3Vec3_zero, 0.5f);
        b3CreateSphereShape(sphereId, shapeDef, sphere);

        massData = b3Body_GetMassData(sphereId);
        massData.inertia = b3MulSM(10.0f / massData.mass, massData.inertia);
        massData.mass = 10.0f;
        b3Body_SetMassData(sphereId, massData);

        for (int i = 0; i < 200; ++i) {
            b3World_Step(worldId, 1.0f / 50.0f, 4);
        }

        float gap = (float) b3Body_GetPosition(sphereId).y - 0.55f;
        assertTrue(b3AbsFloat(gap) < 0.02f);

        b3DestroyWorld(worldId);
    }

    @Test
    void testMotionLockJointRedundant() {
        b3MotionLockJointDef def = b3DefaultMotionLockJointDef();
        def.lockLinearX = true;
        def.lockLinearY = true;
        def.lockLinearZ = true;

        MotionLockScene s = createMotionLockScene(def, b3Vec3_zero);

        b3RevoluteJointDef revoluteDef = b3DefaultRevoluteJointDef();
        revoluteDef.base.bodyIdA = s.groundId;
        revoluteDef.base.bodyIdB = s.bodyId;
        revoluteDef.base.localFrameA.p = new b3Vec3(LOCK_ORIGIN.x - 0.5f, LOCK_ORIGIN.y, LOCK_ORIGIN.z);
        revoluteDef.base.localFrameB.p = new b3Vec3(-0.5f, 0.0f, 0.0f);
        b3CreateRevoluteJoint(s.worldId, revoluteDef);

        stepScene(s.worldId, 120);

        assertTrue(b3Length(b3Body_GetLinearVelocity(s.bodyId)) < 0.1f);
        assertTrue(b3Length(b3Body_GetAngularVelocity(s.bodyId)) < 0.1f);
        assertTrue(b3Joint_GetLinearSeparation(s.jointId) < 0.01f);

        b3DestroyWorld(s.worldId);
    }

    @Test
    void testRevoluteSpringShortWay() {
        checkSpringShortWay(b3_revoluteJoint);
    }

    @Test
    void testWheelSteeringShortWay() {
        checkSpringShortWay(b3_wheelJoint);
    }

    private static JointFixture createJointFixture() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = b3Vec3_zero;

        JointFixture f = new JointFixture();
        f.worldId = b3CreateWorld(worldDef);

        b3BodyDef groundDef = b3DefaultBodyDef();
        f.groundId = b3CreateBody(f.worldId, groundDef);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 4.0f, 0.0f);
        f.bodyId = b3CreateBody(f.worldId, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 1.0f;
        b3BoxHull box = b3MakeCubeHull(0.5f);
        b3CreateHullShape(f.bodyId, shapeDef, box.base);

        return f;
    }

    private static void setCommonFrames(b3JointDef base, JointFixture f) {
        base.bodyIdA = f.groundId;
        base.bodyIdB = f.bodyId;
        base.localFrameA.p = new b3Vec3(0.0f, 4.0f, 0.0f);
        base.localFrameB.p = new b3Vec3(0.0f, 0.0f, 0.0f);
    }

    private static MotionLockScene createMotionLockScene(b3MotionLockJointDef def, b3Vec3 localAnchor) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3(0.0f, -10.0f, 0.0f);

        MotionLockScene s = new MotionLockScene();
        s.worldId = b3CreateWorld(worldDef);

        b3BodyDef groundDef = b3DefaultBodyDef();
        s.groundId = b3CreateBody(s.worldId, groundDef);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(LOCK_ORIGIN.x, LOCK_ORIGIN.y, LOCK_ORIGIN.z);
        bodyDef.enableSleep = false;
        s.bodyId = b3CreateBody(s.worldId, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BoxHull box = b3MakeBoxHull(0.5f, 0.25f, 1.0f);
        b3CreateHullShape(s.bodyId, shapeDef, box.base);

        def.base.bodyIdA = s.groundId;
        def.base.bodyIdB = s.bodyId;
        def.base.localFrameA.p = b3Add(LOCK_ORIGIN, localAnchor);
        def.base.localFrameB.p = localAnchor;
        s.jointId = b3CreateMotionLockJoint(s.worldId, def);
        return s;
    }

    private static void stepScene(b3WorldId worldId, int count) {
        for (int i = 0; i < count; ++i) {
            b3World_Step(worldId, 1.0f / 60.0f, 4);
        }
    }

    private static float runFarMotionLock(b3Vec3 localAnchorB, boolean lockZ) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        b3WorldId worldId = b3CreateWorld(worldDef);

        b3BodyDef groundDef = b3DefaultBodyDef();
        b3BodyId groundId = b3CreateBody(worldId, groundDef);

        // Only the mixed build resolves the half-unit anchor at the original 10,000 km offset.
        float far = B3.b3IsDoublePrecision() ? 1.0e7f : 4096.0f;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = B3.b3OffsetPos(new b3Pos(far, far, far), B3.b3Neg(localAnchorB));
        b3BodyId bodyId = b3CreateBody(worldId, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BoxHull box = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        b3CreateHullShape(bodyId, shapeDef, box.base);

        b3MotionLockJointDef def = b3DefaultMotionLockJointDef();
        def.base.bodyIdA = groundId;
        def.base.bodyIdB = bodyId;
        def.base.localFrameA.p = new b3Vec3(far, far, far);
        def.base.localFrameB.p = localAnchorB;
        def.lockLinearX = true;
        def.lockLinearY = true;
        def.lockLinearZ = lockZ;
        b3JointId jointId = b3CreateMotionLockJoint(worldId, def);

        float maxSeparation = 0.0f;
        for (int i = 0; i < 240; ++i) {
            float push = 20.0f * (float) Math.sin(0.05f * i);
            b3Body_ApplyForceToCenter(bodyId, new b3Vec3(push, 0.0f, push), true);
            b3World_Step(worldId, 1.0f / 60.0f, 4);
            maxSeparation = b3MaxFloat(maxSeparation, b3Joint_GetLinearSeparation(jointId));
        }

        b3DestroyWorld(worldId);
        return maxSeparation;
    }

    private static void checkSpringShortWay(int type) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = b3Vec3_zero;
        b3WorldId worldId = b3CreateWorld(worldDef);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        b3BodyId groundId = b3CreateBody(worldId, bodyDef);

        b3Vec3 axis = type == b3_revoluteJoint ? b3Vec3_axisZ : b3Vec3_axisX;
        bodyDef.type = b3_dynamicBody;
        bodyDef.rotation = b3MakeQuatFromAxisAngle(axis, -3.0f);
        b3BodyId bodyId = b3CreateBody(worldId, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BoxHull box = b3MakeBoxHull(0.5f, 0.1f, 0.1f);
        b3CreateHullShape(bodyId, shapeDef, box.base);

        b3JointId jointId;
        if (type == b3_revoluteJoint) {
            b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
            def.base.bodyIdA = groundId;
            def.base.bodyIdB = bodyId;
            def.enableSpring = true;
            def.hertz = 2.0f;
            def.dampingRatio = 1.0f;
            def.targetAngle = 3.0f;
            jointId = b3CreateRevoluteJoint(worldId, def);
        } else {
            b3WheelJointDef def = b3DefaultWheelJointDef();
            def.base.bodyIdA = groundId;
            def.base.bodyIdB = bodyId;
            def.enableSteering = true;
            def.steeringHertz = 2.0f;
            def.steeringDampingRatio = 1.0f;
            def.maxSteeringTorque = 1000.0f;
            def.targetSteeringAngle = 3.0f;
            jointId = b3CreateWheelJoint(worldId, def);
        }

        float startAngle = type == b3_revoluteJoint ? b3RevoluteJoint_GetAngle(jointId)
                                                    : b3WheelJoint_GetSteeringAngle(jointId);
        assertTrue(Math.abs(startAngle + 3.0f) < 0.01f);

        float closestToZero = B3_PI;
        float angle = startAngle;
        for (int i = 0; i < 180; ++i) {
            b3World_Step(worldId, 1.0f / 60.0f, 4);
            angle = type == b3_revoluteJoint ? b3RevoluteJoint_GetAngle(jointId)
                                             : b3WheelJoint_GetSteeringAngle(jointId);
            closestToZero = b3MinFloat(closestToZero, Math.abs(angle));
        }

        assertTrue(closestToZero > 2.5f);
        assertTrue(Math.abs(angle - 3.0f) < 0.05f);

        b3DestroyWorld(worldId);
    }

    private static void setHeldFrames(
            b3JointDef base, b3BodyId groundId, b3BodyId bodyId, b3Vec3 origin, b3Vec3 anchor, b3Quat q) {
        base.bodyIdA = groundId;
        base.bodyIdB = bodyId;
        base.localFrameA = new b3Transform(b3Add(origin, anchor), q);
        base.localFrameB = new b3Transform(anchor, q);
    }

    private static void checkHeldWeight(int type, float anchorOffset) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3(0.0f, -10.0f, 0.0f);
        b3WorldId worldId = b3CreateWorld(worldDef);

        b3BodyDef groundDef = b3DefaultBodyDef();
        b3BodyId groundId = b3CreateBody(worldId, groundDef);

        b3Vec3 origin = new b3Vec3(0.0f, 4.0f, 0.0f);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(origin.x, origin.y, origin.z);
        bodyDef.enableSleep = false;
        b3BodyId bodyId = b3CreateBody(worldId, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BoxHull box = b3MakeBoxHull(0.5f, 0.25f, 1.0f);
        b3CreateHullShape(bodyId, shapeDef, box.base);

        // Yaw keeps the frame x and z axes level, so neither a slider nor a free spin axis takes gravity
        b3Quat q = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.5f);
        b3Vec3 anchor = b3RotateVector(q, new b3Vec3(0.0f, 0.0f, anchorOffset));

        b3JointId jointId = b3_nullJointId;
        switch (type) {
            case b3_motionLockJoint: {
                b3MotionLockJointDef def = b3DefaultMotionLockJointDef();
                setHeldFrames(def.base, groundId, bodyId, origin, anchor, q);
                def.lockLinearX = true;
                def.lockLinearY = true;
                def.lockLinearZ = true;
                def.lockAngularXY = true;
                jointId = b3CreateMotionLockJoint(worldId, def);
            } break;

            case b3_prismaticJoint: {
                b3PrismaticJointDef def = b3DefaultPrismaticJointDef();
                setHeldFrames(def.base, groundId, bodyId, origin, anchor, q);
                jointId = b3CreatePrismaticJoint(worldId, def);
            } break;

            case b3_revoluteJoint: {
                b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
                setHeldFrames(def.base, groundId, bodyId, origin, anchor, q);
                jointId = b3CreateRevoluteJoint(worldId, def);
            } break;

            case b3_sphericalJoint: {
                b3SphericalJointDef def = b3DefaultSphericalJointDef();
                setHeldFrames(def.base, groundId, bodyId, origin, anchor, q);
                jointId = b3CreateSphericalJoint(worldId, def);
            } break;

            case b3_weldJoint: {
                b3WeldJointDef def = b3DefaultWeldJointDef();
                setHeldFrames(def.base, groundId, bodyId, origin, anchor, q);
                jointId = b3CreateWeldJoint(worldId, def);
            } break;

            case b3_wheelJoint: {
                b3WheelJointDef def = b3DefaultWheelJointDef();
                setHeldFrames(def.base, groundId, bodyId, origin, anchor, q);
                jointId = b3CreateWheelJoint(worldId, def);
            } break;

            default:
                throw new AssertionError(type);
        }

        for (int i = 0; i < 120; ++i) {
            b3World_Step(worldId, 1.0f / 60.0f, 4);
        }

        float weight = 10.0f * b3Body_GetMass(bodyId);
        b3Vec3 expectedForce = new b3Vec3(0.0f, weight, 0.0f);
        b3Vec3 expectedTorque = b3Neg(b3Cross(anchor, expectedForce));

        b3Vec3 force = b3Joint_GetConstraintForce(jointId);
        b3Vec3 torque = b3Joint_GetConstraintTorque(jointId);
        assertTrue(Math.abs(b3Length(b3Sub(force, expectedForce))) < 0.02f * weight);
        assertTrue(Math.abs(b3Length(b3Sub(torque, expectedTorque))) < 0.02f * weight);

        float torqueLength = b3Length(expectedTorque);
        b3Joint_SetForceThreshold(jointId, Float.MAX_VALUE);
        b3Joint_SetTorqueThreshold(jointId, 1.1f * torqueLength + 0.05f * weight);
        b3World_Step(worldId, 1.0f / 60.0f, 4);
        assertTrue(b3World_GetJointEvents(worldId).count == 0);

        if (torqueLength > 0.1f * weight) {
            b3Joint_SetTorqueThreshold(jointId, 0.9f * torqueLength);
            b3World_Step(worldId, 1.0f / 60.0f, 4);
            b3JointEvents events = b3World_GetJointEvents(worldId);
            assertTrue(events.count == 1 && events.jointEvents[0].jointId.index1 == jointId.index1
                    && events.jointEvents[0].jointId.generation == jointId.generation
                    && events.jointEvents[0].jointId.world0 == jointId.world0);
        }

        b3Joint_SetTorqueThreshold(jointId, Float.MAX_VALUE);

        // A body that cannot rotate needs no angular impulse, so none may linger for warm starting
        b3Body_SetFixedRotation(bodyId, true);
        b3World_Step(worldId, 1.0f / 60.0f, 4);

        force = b3Joint_GetConstraintForce(jointId);
        torque = b3Joint_GetConstraintTorque(jointId);
        assertTrue(Math.abs(b3Length(b3Sub(force, expectedForce))) < 0.02f * weight);
        assertEquals(0.0f, b3Length(torque), "type " + type + " offset " + anchorOffset);

        b3DestroyWorld(worldId);
    }

    private static b3JointId createReleaseJoint(JointFixture f, int releaseCase) {
        switch (releaseCase) {
            case MOTOR_SPRING_FORCE:
            case MOTOR_LINEAR_HERTZ: {
                b3MotorJointDef def = b3DefaultMotorJointDef();
                setCommonFrames(def.base, f);
                def.linearHertz = 5.0f;
                def.linearDampingRatio = 1.0f;
                def.maxSpringForce = 1000.0f;
                return b3CreateMotorJoint(f.worldId, def);
            }

            case MOTOR_VELOCITY_FORCE: {
                b3MotorJointDef def = b3DefaultMotorJointDef();
                setCommonFrames(def.base, f);
                def.maxVelocityForce = 1000.0f;
                return b3CreateMotorJoint(f.worldId, def);
            }

            case MOTOR_SPRING_TORQUE:
            case MOTOR_ANGULAR_HERTZ: {
                b3MotorJointDef def = b3DefaultMotorJointDef();
                setCommonFrames(def.base, f);
                def.angularHertz = 5.0f;
                def.angularDampingRatio = 1.0f;
                def.maxSpringTorque = 1000.0f;
                return b3CreateMotorJoint(f.worldId, def);
            }

            case MOTOR_VELOCITY_TORQUE: {
                b3MotorJointDef def = b3DefaultMotorJointDef();
                setCommonFrames(def.base, f);
                def.maxVelocityTorque = 1000.0f;
                return b3CreateMotorJoint(f.worldId, def);
            }

            case DISTANCE_HERTZ:
            case DISTANCE_LIMIT: {
                b3DistanceJointDef def = b3DefaultDistanceJointDef();
                def.base.bodyIdA = f.groundId;
                def.base.bodyIdB = f.bodyId;
                def.base.localFrameA.p = new b3Vec3(0.0f, 6.0f, 0.0f);
                def.length = 2.0f;
                def.enableSpring = true;
                if (releaseCase == DISTANCE_HERTZ) {
                    def.hertz = 5.0f;
                    def.dampingRatio = 1.0f;
                } else {
                    def.enableLimit = true;
                    def.maxLength = 2.0f;
                }
                return b3CreateDistanceJoint(f.worldId, def);
            }

            default: {
                b3ParallelJointDef def = b3DefaultParallelJointDef();
                setCommonFrames(def.base, f);
                def.hertz = 5.0f;
                def.dampingRatio = 1.0f;
                def.maxTorque = 1000.0f;
                return b3CreateParallelJoint(f.worldId, def);
            }
        }
    }

    private static void releaseJoint(b3JointId jointId, int releaseCase) {
        switch (releaseCase) {
            case MOTOR_SPRING_FORCE:
                b3MotorJoint_SetMaxSpringForce(jointId, 0.0f);
                break;
            case MOTOR_LINEAR_HERTZ:
                b3MotorJoint_SetLinearHertz(jointId, 0.0f);
                break;
            case MOTOR_VELOCITY_FORCE:
                b3MotorJoint_SetMaxVelocityForce(jointId, 0.0f);
                break;
            case MOTOR_SPRING_TORQUE:
                b3MotorJoint_SetMaxSpringTorque(jointId, 0.0f);
                break;
            case MOTOR_ANGULAR_HERTZ:
                b3MotorJoint_SetAngularHertz(jointId, 0.0f);
                break;
            case MOTOR_VELOCITY_TORQUE:
                b3MotorJoint_SetMaxVelocityTorque(jointId, 0.0f);
                break;
            case DISTANCE_HERTZ:
                b3DistanceJoint_SetSpringHertz(jointId, 0.0f);
                break;
            case DISTANCE_LIMIT:
                b3DistanceJoint_EnableLimit(jointId, false);
                break;
            default:
                b3ParallelJoint_SetMaxTorque(jointId, 0.0f);
                break;
        }
    }
}
