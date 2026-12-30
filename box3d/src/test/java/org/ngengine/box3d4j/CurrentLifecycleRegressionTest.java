package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_Disable;
import static org.ngengine.box3d4j.B3.b3Body_Enable;
import static org.ngengine.box3d4j.B3.b3Body_GetContactCapacity;
import static org.ngengine.box3d4j.B3.b3Body_SetType;
import static org.ngengine.box3d4j.B3.b3CreateBakedCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCompound;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWeldJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWeldJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyCompound;
import static org.ngengine.box3d4j.B3.b3DestroyShape;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Validate;
import static org.ngengine.box3d4j.B3.b3Joint_IsAwake;
import static org.ngengine.box3d4j.B3.b3Joint_IsValid;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Current native joint ownership, destroyed enlarged proxies and compound census regressions.
 */
final class CurrentLifecycleRegressionTest {
    @Test
    void TestCreateJointClearsContacts() {
        b3WorldId w = world();
        try {
            b3BodyId a = box(w, b3_dynamicBody, 0);
            b3BodyId b = box(w, b3_dynamicBody, 0.5f);
            step(w);
            assertTrue(b3Body_GetContactCapacity(a) > 0);
            b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
            def.base.bodyIdA = a;
            def.base.bodyIdB = b;
            def.base.collideConnected = false;
            b3CreateRevoluteJoint(w, def);
            assertEquals(0, b3Body_GetContactCapacity(a));
            assertEquals(0, b3Body_GetContactCapacity(b));
            step(w);
            assertEquals(0, b3Body_GetContactCapacity(a));
        } finally {
            b3DestroyWorld(w);
        }
    }

    @Test
    void TestNonDynamicJointDisable() {
        b3WorldId w = world();
        try {
            b3BodyId a = box(w, b3_dynamicBody, 0);
            b3BodyId b = box(w, b3_dynamicBody, 2);
            b3WeldJointDef def = b3DefaultWeldJointDef();
            def.base.bodyIdA = a;
            def.base.bodyIdB = b;
            b3JointId weld = b3CreateWeldJoint(w, def);
            b3Body_SetType(a, b3_staticBody);
            b3Body_SetType(b, b3_kinematicBody);
            step(w);
            b3Body_Disable(b);
            step(w);
            b3Body_Enable(b);
            step(w);
            assertTrue(b3Joint_IsValid(weld));
            assertFalse(b3Joint_IsAwake(weld));
            b3Body_SetType(b, b3_dynamicBody);
            step(w);
            assertTrue(b3Joint_IsAwake(weld));
            b3BodyId c = box(w, b3_kinematicBody, 4);
            b3RevoluteJointDef revolute = b3DefaultRevoluteJointDef();
            revolute.base.bodyIdA = a;
            revolute.base.bodyIdB = c;
            b3JointId joint = b3CreateRevoluteJoint(w, revolute);
            b3Body_Disable(c);
            b3Body_Enable(c);
            step(w);
            assertFalse(b3Joint_IsAwake(joint));
        } finally {
            b3DestroyWorld(w);
        }
    }

    @Test
    void TestEnlargedProxyDestroyed() {
        b3WorldId w = world();
        try {
            b3BodyDef def = b3DefaultBodyDef();
            def.type = b3_dynamicBody;
            b3ShapeDef shape = b3DefaultShapeDef();
            b3Sphere sphere = new b3Sphere(b3Vec3_zero, 0.25f);
            for (int i = 0; i < 8; ++i) {
                def.position = new b3Pos(2 * i, 0, 0);
                b3CreateSphereShape(b3CreateBody(w, def), shape, sphere);
            }
            def.position = new b3Pos(7, 1, 0);
            def.linearVelocity = new b3Vec3(6, 0, 0);
            b3BodyId mover = b3CreateBody(w, def);
            b3CreateSphereShape(mover, shape, sphere);
            b3DynamicTree tree = B3WorldPort.getBroadPhaseForTest(w).trees[b3_dynamicBody];
            step(w);
            assertTrue(moved(tree) > 0);
            b3DestroyBody(mover);
            b3DynamicTree_Validate(tree);
            assertEquals(0, moved(tree));
            step(w);
            assertEquals(0, moved(tree));
            assertTrue(tree.dfsOrdered);
        } finally {
            b3DestroyWorld(w);
        }
    }

    @Test
    void TestCompoundShapeCount() {
        b3WorldId w = world();
        b3CompoundHullDef child = new b3CompoundHullDef();
        child.hull = b3MakeCubeHull(1).base;
        b3CompoundDef def = new b3CompoundDef();
        def.hulls = new b3CompoundHullDef[] { child };
        def.hullCount = 1;
        b3CompoundData compound = b3CreateCompound(def);
        try {
            assertEquals(0, B3WorldPort.getCompoundShapeCountForTest(w));
            b3BodyId a = b3CreateBody(w, b3DefaultBodyDef());
            b3ShapeId shape = b3CreateBakedCompoundShape(a, b3DefaultShapeDef(), compound);
            assertEquals(1, B3WorldPort.getCompoundShapeCountForTest(w));
            b3DestroyShape(shape, true);
            assertEquals(0, B3WorldPort.getCompoundShapeCountForTest(w));
            b3DestroyBody(a);
            a = b3CreateBody(w, b3DefaultBodyDef());
            b3CreateBakedCompoundShape(a, b3DefaultShapeDef(), compound);
            assertEquals(1, B3WorldPort.getCompoundShapeCountForTest(w));
            b3DestroyBody(a);
            assertEquals(0, B3WorldPort.getCompoundShapeCountForTest(w));
        } finally {
            b3DestroyWorld(w);
            b3DestroyCompound(compound);
        }
    }

    private static int moved(b3DynamicTree tree) {
        int count = 0;
        for (int i = 0; i < tree.nodeEnd; ++i) {
            if ((tree.nodes[i].flagIndex & B3PairedTree.MOVED) != 0) {
                ++count;
            }
        }
        return count;
    }

    private static b3WorldId world() {
        b3WorldDef def = b3DefaultWorldDef();
        def.gravity = b3Vec3_zero;
        return b3CreateWorld(def);
    }

    private static b3BodyId box(b3WorldId w, int type, float x) {
        b3BodyDef body = b3DefaultBodyDef();
        body.type = type;
        body.position = new b3Pos(x, 0, 0);
        b3BodyId id = b3CreateBody(w, body);
        b3ShapeDef shape = b3DefaultShapeDef();
        shape.density = 1;
        b3CreateHullShape(id, shape, b3MakeCubeHull(0.5f).base);
        return id;
    }

    private static void step(b3WorldId w) {
        b3World_Step(w, 1.0f / 60, 4);
    }
}
