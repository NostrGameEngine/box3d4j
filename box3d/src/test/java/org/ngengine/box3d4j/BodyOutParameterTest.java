package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_ApplyForceToCenter;
import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetRotation;
import static org.ngengine.box3d4j.B3.b3Body_IsAwake;
import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetAwake;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3DotQuat;
import static org.ngengine.box3d4j.B3.b3GetTwistAngle;
import static org.ngengine.box3d4j.B3.b3InvMulQuat;
import static org.ngengine.box3d4j.B3.b3Joint_GetLocalFrameA;
import static org.ngengine.box3d4j.B3.b3Joint_GetLocalFrameB;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3NegateQuat;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_GetAngle;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.Test;

final class BodyOutParameterTest {
    @Test
    void reusableBodySnapshotsMatchValueGettersAndSleepingVelocityIsZero() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef definition = b3DefaultBodyDef();
            definition.type = b3_dynamicBody;
            definition.position = new b3Pos(1, 2, 3);
            b3BodyId body = b3CreateBody(world, definition);
            b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .5f));
            b3Body_SetLinearVelocity(body, new b3Vec3(4, 5, 6));
            b3Body_SetAngularVelocity(body, new b3Vec3(7, 8, 9));

            b3Pos position = new b3Pos(-1, -1, -1);
            b3Quat rotation = new b3Quat(1, 2, 3, 4);
            b3Vec3 linear = new b3Vec3(-1, -1, -1);
            b3Vec3 angular = new b3Vec3(-1, -1, -1);
            b3Body_GetPosition(body, position);
            b3Body_GetRotation(body, rotation);
            b3Body_GetLinearVelocity(body, linear);
            b3Body_GetAngularVelocity(body, angular);
            assertEquals(b3Body_GetPosition(body).x, position.x);
            assertEquals(b3Body_GetPosition(body).y, position.y);
            assertEquals(b3Body_GetPosition(body).z, position.z);
            assertEquals(b3Body_GetRotation(body).s, rotation.s);
            assertEquals(4, linear.x);
            assertEquals(5, linear.y);
            assertEquals(6, linear.z);
            assertEquals(7, angular.x);
            assertEquals(8, angular.y);
            assertEquals(9, angular.z);

            b3Body_SetAwake(body, false);
            b3Body_GetLinearVelocity(body, linear);
            b3Body_GetAngularVelocity(body, angular);
            assertEquals(0, b3Length(linear));
            assertEquals(0, b3Length(angular));
            assertThrows(IllegalArgumentException.class, () -> b3Body_GetPosition(body, null));
            assertThrows(IllegalArgumentException.class, () -> b3Body_GetLinearVelocity(body, null));
            b3DestroyBody(body);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void centerForceAccumulationMatchesOneEquivalentForceAndKeepsWakeSemantics() {
        b3WorldDef definition = b3DefaultWorldDef();
        definition.gravity.set(0, 0, 0);
        definition.enableSleep = false;
        b3WorldId world = b3CreateWorld(definition);
        try {
            b3BodyDef bodyDefinition = b3DefaultBodyDef();
            bodyDefinition.type = b3_dynamicBody;
            bodyDefinition.position = new b3Pos(-1, 0, 0);
            b3BodyId accumulated = b3CreateBody(world, bodyDefinition);
            bodyDefinition.position = new b3Pos(1, 0, 0);
            b3BodyId equivalent = b3CreateBody(world, bodyDefinition);
            b3ShapeDef shape = b3DefaultShapeDef();
            b3CreateSphereShape(accumulated, shape, new b3Sphere(new b3Vec3(), .5f));
            b3CreateSphereShape(equivalent, shape, new b3Sphere(new b3Vec3(), .5f));

            b3Body_SetAwake(accumulated, false);
            b3Body_ApplyForceToCenter(accumulated, new b3Vec3(2, 0, 0), false);
            assertFalse(b3Body_IsAwake(accumulated));
            b3Body_ApplyForceToCenter(accumulated, new b3Vec3(2, 0, 0), true);
            b3Body_ApplyForceToCenter(accumulated, new b3Vec3(3, 0, 0), true);
            b3Body_ApplyForceToCenter(equivalent, new b3Vec3(5, 0, 0), true);
            b3World_Step(world, 1 / 60f, 2);

            b3Vec3 accumulatedVelocity = b3Body_GetLinearVelocity(accumulated);
            b3Vec3 equivalentVelocity = b3Body_GetLinearVelocity(equivalent);
            assertEquals(equivalentVelocity.x, accumulatedVelocity.x, 1e-6f);
            assertEquals(equivalentVelocity.y, accumulatedVelocity.y, 1e-6f);
            assertEquals(equivalentVelocity.z, accumulatedVelocity.z, 1e-6f);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void revoluteAngleMatchesQuaternionParityForMovingFrames() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId bodyA = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef bodyDefinition = b3DefaultBodyDef();
            bodyDefinition.type = b3_dynamicBody;
            b3BodyId bodyB = b3CreateBody(world, bodyDefinition);
            b3RevoluteJointDef definition = b3DefaultRevoluteJointDef();
            definition.base.bodyIdA = bodyA;
            definition.base.bodyIdB = bodyB;
            definition.base.localFrameA.q = b3MakeQuatFromAxisAngle(b3Vec3_axisX, .3f);
            definition.base.localFrameB.q = b3MakeQuatFromAxisAngle(b3Vec3_axisY, -.4f);
            b3JointId joint = b3CreateRevoluteJoint(world, definition);
            for (float angle : new float[] { -2.0f, -.7f, 0, .8f, 2.4f }) {
                b3Body_SetTransform(bodyA, new b3Pos(), b3MakeQuatFromAxisAngle(b3Vec3_axisY, .2f * angle));
                b3Body_SetTransform(bodyB, new b3Pos(), b3MakeQuatFromAxisAngle(b3Vec3_axisZ, angle));
                b3Quat frameA = b3MulQuat(b3Body_GetRotation(bodyA), b3Joint_GetLocalFrameA(joint).q);
                b3Quat frameB = b3MulQuat(b3Body_GetRotation(bodyB), b3Joint_GetLocalFrameB(joint).q);
                if (b3DotQuat(frameA, frameB) < 0) {
                    frameB = b3NegateQuat(frameB);
                }
                assertEquals(b3GetTwistAngle(b3InvMulQuat(frameA, frameB)), b3RevoluteJoint_GetAngle(joint),
                        1e-6f);
            }
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void revoluteAnglePreservesNearPiAndEquivalentHemisphereParity() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId bodyA = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef bodyDefinition = b3DefaultBodyDef();
            bodyDefinition.type = b3_dynamicBody;
            b3BodyId bodyB = b3CreateBody(world, bodyDefinition);
            b3RevoluteJointDef definition = b3DefaultRevoluteJointDef();
            definition.base.bodyIdA = bodyA;
            definition.base.bodyIdB = bodyB;
            b3JointId joint = b3CreateRevoluteJoint(world, definition);
            // Float-rounding boundary fixtures near the two pi hemispheres.
            b3Quat[][] cases = {
                    { new b3Quat(.904511094f, -.314169228f, .045957834f, -.284684539f),
                            new b3Quat(-.195825919f, -.212434277f, -.805270612f, -.517748177f) },
                    { new b3Quat(.630088389f, .486757308f, .573784232f, .191905156f),
                            new b3Quat(.595473051f, -.753897071f, -.100847945f, .258613169f) }
            };
            for (b3Quat[] pair : cases) {
                for (int hemisphere = 0; hemisphere < 2; hemisphere++) {
                    b3Quat bodyBRotation = hemisphere == 0 ? pair[1]
                            : new b3Quat(-pair[1].v.x, -pair[1].v.y, -pair[1].v.z, -pair[1].s);
                    b3Body_SetTransform(bodyA, new b3Pos(), pair[0]);
                    b3Body_SetTransform(bodyB, new b3Pos(), bodyBRotation);
                    b3Quat frameA = b3MulQuat(b3Body_GetRotation(bodyA), b3Joint_GetLocalFrameA(joint).q);
                    b3Quat frameB = b3MulQuat(b3Body_GetRotation(bodyB), b3Joint_GetLocalFrameB(joint).q);
                    if (b3DotQuat(frameA, frameB) < 0) {
                        frameB = b3NegateQuat(frameB);
                    }
                    float expected = b3GetTwistAngle(b3InvMulQuat(frameA, frameB));
                    assertEquals(expected, b3RevoluteJoint_GetAngle(joint), 1e-6f);
                    assertEquals(Math.copySign((float) Math.PI, expected), expected, .001f);
                }
            }
        } finally {
            b3DestroyWorld(world);
        }
    }
}
