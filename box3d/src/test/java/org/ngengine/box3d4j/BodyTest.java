package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_ApplyMassFromShapes;
import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_IsAwake;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetAwake;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetMassData;
import static org.ngengine.box3d4j.B3.b3Body_SetTargetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

final class BodyTest {
    @Test
    void definitionsAndReturnedValuesAreCopied() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef def = b3DefaultBodyDef();
            def.type = b3_dynamicBody;
            def.position = new b3Pos(1, 2, 3);
            def.linearVelocity = new b3Vec3(4, 5, 6);
            b3BodyId body = b3CreateBody(world, def);
            def.position.set(9, 9, 9);
            def.linearVelocity.set(9, 9, 9);
            assertEquals(1, b3Body_GetPosition(body).x);
            assertEquals(4, b3Body_GetLinearVelocity(body).x);
            b3Pos p = b3Body_GetPosition(body);
            p.x = 20;
            assertEquals(1, b3Body_GetPosition(body).x);
            b3DestroyBody(body);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void lifetimesUseLifoIdsAndMonotonicSlotGenerations() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId a = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyId b = b3CreateBody(world, b3DefaultBodyDef());
            b3DestroyBody(a);
            b3DestroyBody(b);
            b3BodyId c = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyId d = b3CreateBody(world, b3DefaultBodyDef());
            assertEquals(b.index1, c.index1);
            assertEquals(a.index1, d.index1);
            assertEquals(2, c.generation);
            assertEquals(2, d.generation);
            assertFalse(b3Body_IsValid(a));
            assertFalse(b3Body_IsValid(b));
            b3DestroyBody(c);
            b3DestroyBody(d);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void invalidDefinitionsAndHandlesAreRejected() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            assertThrows(IllegalArgumentException.class, () -> b3CreateBody(world, new b3BodyDef()));
            b3BodyDef bad = b3DefaultBodyDef();
            bad.linearDamping = -1;
            assertThrows(IllegalArgumentException.class, () -> b3CreateBody(world, bad));
            assertFalse(b3Body_IsValid(null));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void massCenterRoundTripPreservesVelocityAtTheOriginalCenterOfMass() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 0.5f));

            b3Body_SetLinearVelocity(body, new b3Vec3(2.0f, -1.0f, 0.5f));
            b3Body_SetAngularVelocity(body, new b3Vec3(0.0f, 0.0f, 1.0f));
            b3MassData massData = new b3MassData();
            massData.mass = 2.0f;
            massData.center = new b3Vec3(0.0f, 1.0f, 0.0f);
            massData.inertia = new b3Matrix3(b3Vec3_axisX, b3Vec3_axisY, b3Vec3_axisZ);
            b3Body_SetMassData(body, massData);

            b3Body_ApplyMassFromShapes(body);

            b3Vec3 velocity = b3Body_GetLinearVelocity(body);
            assertEquals(2.0f, velocity.x);
            assertEquals(-1.0f, velocity.y);
            assertEquals(0.5f, velocity.z);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void targetTransformRespectsSleepingWakePolicyAndComputesVelocities() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef def = b3DefaultBodyDef();
            def.type = b3_dynamicBody;
            b3BodyId body = b3CreateBody(world, def);
            b3Body_SetAwake(body, false);
            b3WorldTransform target = new b3WorldTransform(new b3Pos(1.0f, 2.0f, 3.0f),
                    new b3Quat(new b3Vec3(0.0f, 0.0f, 0.6f), 0.8f));

            b3Body_SetTargetTransform(body, target, 1.0f / 60.0f, false);
            assertFalse(b3Body_IsAwake(body));
            b3Vec3 linear = b3Body_GetLinearVelocity(body);
            b3Vec3 angular = b3Body_GetAngularVelocity(body);
            assertEquals(0.0f, linear.x);
            assertEquals(0.0f, linear.y);
            assertEquals(0.0f, linear.z);
            assertEquals(0.0f, angular.x);
            assertEquals(0.0f, angular.y);
            assertEquals(0.0f, angular.z);

            b3Body_SetTargetTransform(body, target, 1.0f / 60.0f, true);
            assertTrue(b3Body_IsAwake(body));
            linear = b3Body_GetLinearVelocity(body);
            angular = b3Body_GetAngularVelocity(body);
            assertEquals(60.0f, linear.x, 1.0e-4f);
            assertEquals(120.0f, linear.y, 1.0e-4f);
            assertEquals(180.0f, linear.z, 1.0e-4f);
            assertEquals(0.0f, angular.x);
            assertEquals(0.0f, angular.y);
            assertEquals(72.0f, angular.z, 1.0e-4f);
        } finally {
            b3DestroyWorld(world);
        }
    }
}
