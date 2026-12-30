package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_Disable;
import static org.ngengine.box3d4j.B3.b3Body_Enable;
import static org.ngengine.box3d4j.B3.b3Body_GetContactCapacity;
import static org.ngengine.box3d4j.B3.b3Body_SetType;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateWeldJoint;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWeldJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Joint_IsAwake;
import static org.ngengine.box3d4j.B3.b3Joint_IsValid;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Translations of the stable upstream joint regressions for issues 164 and contact invalidation.
 */
final class CurrentUpstreamJointTest {
    @Test
    void creatingANonCollidingJointClearsExistingContacts() {
        b3WorldDef wd = b3DefaultWorldDef();
        wd.gravity = new b3Vec3();
        b3WorldId world = B3.b3CreateWorld(wd);
        try {
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            b3BodyId a = b3CreateBody(world, bd);
            bd.position = new b3Pos(.5f, 0, 0);
            b3BodyId b = b3CreateBody(world, bd);
            b3ShapeDef sd = b3DefaultShapeDef();
            sd.density = 1;
            b3BoxHull box = b3MakeBoxHull(.5f, .5f, .5f);
            b3CreateHullShape(a, sd, box.base);
            b3CreateHullShape(b, sd, box.base);
            b3World_Step(world, 1f / 60, 4);
            assertTrue(b3Body_GetContactCapacity(a) > 0);
            b3RevoluteJointDef jd = b3DefaultRevoluteJointDef();
            jd.base.bodyIdA = a;
            jd.base.bodyIdB = b;
            jd.base.collideConnected = false;
            b3CreateRevoluteJoint(world, jd);
            assertEquals(0, b3Body_GetContactCapacity(a));
            assertEquals(0, b3Body_GetContactCapacity(b));
            b3World_Step(world, 1f / 60, 4);
            assertEquals(0, b3Body_GetContactCapacity(a));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void disablingNonDynamicJointEndpointsPreservesTheStaticSolverSet() {
        b3WorldDef wd = b3DefaultWorldDef();
        wd.gravity = new b3Vec3();
        b3WorldId world = B3.b3CreateWorld(wd);
        try {
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            b3BodyId a = b3CreateBody(world, bd);
            bd.position = new b3Pos(2, 0, 0);
            b3BodyId b = b3CreateBody(world, bd);
            b3ShapeDef sd = b3DefaultShapeDef();
            b3BoxHull box = b3MakeCubeHull(.5f);
            b3CreateHullShape(a, sd, box.base);
            b3CreateHullShape(b, sd, box.base);
            b3WeldJointDef wdJoint = b3DefaultWeldJointDef();
            wdJoint.base.bodyIdA = a;
            wdJoint.base.bodyIdB = b;
            b3JointId weld = b3CreateWeldJoint(world, wdJoint);
            b3Body_SetType(a, b3_staticBody);
            b3Body_SetType(b, b3_kinematicBody);
            b3World_Step(world, 1f / 60, 4);
            assertFalse(b3Joint_IsAwake(weld));
            b3Body_Disable(b);
            b3World_Step(world, 1f / 60, 4);
            b3Body_Enable(b);
            b3World_Step(world, 1f / 60, 4);
            assertTrue(b3Joint_IsValid(weld));
            assertFalse(b3Joint_IsAwake(weld));
            b3Body_SetType(b, b3_dynamicBody);
            b3World_Step(world, 1f / 60, 4);
            assertTrue(b3Joint_IsAwake(weld));
            bd.type = b3_kinematicBody;
            bd.position = new b3Pos(4, 0, 0);
            b3BodyId c = b3CreateBody(world, bd);
            b3CreateHullShape(c, sd, box.base);
            b3RevoluteJointDef rd = b3DefaultRevoluteJointDef();
            rd.base.bodyIdA = a;
            rd.base.bodyIdB = c;
            b3JointId revolute = b3CreateRevoluteJoint(world, rd);
            b3Body_Disable(c);
            b3Body_Enable(c);
            b3World_Step(world, 1f / 60, 4);
            assertFalse(b3Joint_IsAwake(revolute));
        } finally {
            b3DestroyWorld(world);
        }
    }
}
