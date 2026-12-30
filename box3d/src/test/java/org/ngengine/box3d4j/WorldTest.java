package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_IsAwake;
import static org.ngengine.box3d4j.B3.b3Body_SetAwake;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultExplosionDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3World_Explode;
import static org.ngengine.box3d4j.B3.b3World_GetGravity;
import static org.ngengine.box3d4j.B3.b3World_GetUserData;
import static org.ngengine.box3d4j.B3.b3World_IsValid;
import static org.ngengine.box3d4j.B3.b3World_SetUserData;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

final class WorldTest {
    @Test
    void definitionsAreCopiedAndReturnedValuesDoNotAliasWorldState() {
        b3WorldDef def = b3DefaultWorldDef();
        def.gravity.set(2.0f, 3.0f, 4.0f);
        def.capacity.dynamicShapeCount = 7;
        Object initialData = new Object();
        def.userData = initialData;
        b3WorldId worldId = b3CreateWorld(def);
        try {
            def.gravity.set(9.0f, 9.0f, 9.0f);
            b3Vec3 gravity = b3World_GetGravity(worldId);
            assertEquals(2.0f, gravity.x);
            assertEquals(3.0f, gravity.y);
            assertEquals(4.0f, gravity.z);
            gravity.set(-1.0f, -1.0f, -1.0f);
            assertEquals(2.0f, b3World_GetGravity(worldId).x);
            assertSame(initialData, b3World_GetUserData(worldId));

            Object replacement = new Object();
            b3World_SetUserData(worldId, replacement);
            assertSame(replacement, b3World_GetUserData(worldId));
        } finally {
            b3DestroyWorld(worldId);
        }
    }

    @Test
    void staleAndMalformedHandlesAreRejected() {
        b3WorldId first = b3CreateWorld(b3DefaultWorldDef());
        b3DestroyWorld(first);
        assertFalse(b3World_IsValid(first));
        assertFalse(b3World_IsValid(null));
        assertFalse(b3World_IsValid(new b3WorldId(0, 0)));
        assertThrows(IllegalArgumentException.class, () -> b3World_GetGravity(first));

        b3WorldId second = b3CreateWorld(b3DefaultWorldDef());
        try {
            assertEquals(first.index1, second.index1);
            assertEquals((first.generation + 1) & 0xFFFF, second.generation);
            assertTrue(b3World_IsValid(second));
        } finally {
            b3DestroyWorld(second);
        }
    }

    @Test
    void createRequiresAnInitializedDefinition() {
        assertThrows(IllegalArgumentException.class, () -> b3CreateWorld(null));
        assertThrows(IllegalArgumentException.class, () -> b3CreateWorld(new b3WorldDef()));
    }

    @Test
    void explosionUsesProjectedAreaFalloffFilteringAndWakesBodies() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(2.0f, 0.0f, 0.0f);
            b3BodyId affected = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            shapeDef.filter.categoryBits = 0x4L;
            b3CreateSphereShape(affected, shapeDef, new b3Sphere(new b3Vec3(), 1.0f));
            b3Body_SetAwake(affected, false);

            bodyDef.position = new b3Pos(2.0f, 3.0f, 0.0f);
            b3BodyId filtered = b3CreateBody(world, bodyDef);
            shapeDef.filter.categoryBits = 0x8L;
            b3CreateSphereShape(filtered, shapeDef, new b3Sphere(new b3Vec3(), 1.0f));

            b3ExplosionDef explosion = b3DefaultExplosionDef();
            explosion.maskBits = 0x4L;
            explosion.position = new b3Pos();
            explosion.radius = 0.0f;
            explosion.falloff = 5.0f;
            explosion.impulsePerArea = 10.0f;
            b3World_Explode(world, explosion);

            assertTrue(b3Body_IsAwake(affected));
            b3Vec3 velocity = b3Body_GetLinearVelocity(affected);
            assertEquals(6.0f, velocity.x, 2.0e-5f);
            assertEquals(0.0f, velocity.y, 1.0e-6f);
            assertEquals(0.0f, velocity.z, 1.0e-6f);
            assertEquals(0.0f, b3Length(b3Body_GetAngularVelocity(affected)), 1.0e-6f);
            assertEquals(0.0f, b3Length(b3Body_GetLinearVelocity(filtered)), 1.0e-6f);
        } finally {
            b3DestroyWorld(world);
        }
    }
}
