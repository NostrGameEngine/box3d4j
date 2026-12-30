package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_MAX_WORLDS;
import static org.ngengine.box3d4j.B3.b3Body_EnableContactRecycling;
import static org.ngengine.box3d4j.B3.b3Body_EnableSleep;
import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetRotation;
import static org.ngengine.box3d4j.B3.b3Body_IsBullet;
import static org.ngengine.box3d4j.B3.b3Body_IsContactRecyclingEnabled;
import static org.ngengine.box3d4j.B3.b3Body_IsSleepEnabled;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3Body_SetBullet;
import static org.ngengine.box3d4j.B3.b3Body_SetFixedRotation;
import static org.ngengine.box3d4j.B3.b3Contact_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCompound;
import static org.ngengine.box3d4j.B3.b3CreateCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultExplosionDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyCompound;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3World_EnableContinuous;
import static org.ngengine.box3d4j.B3.b3World_EnableSleeping;
import static org.ngengine.box3d4j.B3.b3World_EnableWarmStarting;
import static org.ngengine.box3d4j.B3.b3World_Explode;
import static org.ngengine.box3d4j.B3.b3World_GetAwakeBodyCount;
import static org.ngengine.box3d4j.B3.b3World_GetBodyEvents;
import static org.ngengine.box3d4j.B3.b3World_GetContactEvents;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_GetGravity;
import static org.ngengine.box3d4j.B3.b3World_GetHitEventThreshold;
import static org.ngengine.box3d4j.B3.b3World_GetMaximumLinearSpeed;
import static org.ngengine.box3d4j.B3.b3World_GetRestitutionThreshold;
import static org.ngengine.box3d4j.B3.b3World_GetSensorEvents;
import static org.ngengine.box3d4j.B3.b3World_GetUserData;
import static org.ngengine.box3d4j.B3.b3World_IsContinuousEnabled;
import static org.ngengine.box3d4j.B3.b3World_IsSleepingEnabled;
import static org.ngengine.box3d4j.B3.b3World_IsValid;
import static org.ngengine.box3d4j.B3.b3World_IsWarmStartingEnabled;
import static org.ngengine.box3d4j.B3.b3World_SetContactTuning;
import static org.ngengine.box3d4j.B3.b3World_SetCustomFilterCallback;
import static org.ngengine.box3d4j.B3.b3World_SetGravity;
import static org.ngengine.box3d4j.B3.b3World_SetHitEventThreshold;
import static org.ngengine.box3d4j.B3.b3World_SetMaximumLinearSpeed;
import static org.ngengine.box3d4j.B3.b3World_SetPreSolveCallback;
import static org.ngengine.box3d4j.B3.b3World_SetRestitutionThreshold;
import static org.ngengine.box3d4j.B3.b3World_SetUserData;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_nullBodyId;
import static org.ngengine.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.ngengine.box3d4j.samples.MeshDropUnitTest;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

/**
 * Direct ports of the flag-synchronization regressions in upstream test_world.c.
 */
final class WorldUpstreamRegressionTest {
    /**
     * Direct port of upstream WorldTest / HelloWorld.
     */
    @Test
    void helloWorldSettlesTheCubeOnTheGround() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3(0.0f, -10.0f, 0.0f);
        b3WorldId world = b3CreateWorld(worldDef);
        b3Pos position;
        b3Quat rotation;
        try {
            assertTrue(b3World_IsValid(world));
            b3BodyDef groundDef = b3DefaultBodyDef();
            groundDef.position = new b3Pos(0.0f, -10.0f, 0.0f);
            b3BodyId ground = b3CreateBody(world, groundDef);
            assertTrue(b3Body_IsValid(ground));
            b3CreateHullShape(ground, b3DefaultShapeDef(),
                    b3MakeBoxHull(50.0f, 10.0f, 50.0f).base);

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(0.0f, 4.0f, 0.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            shapeDef.baseMaterial.friction = 0.3f;
            b3CreateHullShape(body, shapeDef, b3MakeCubeHull(1.0f).base);

            for (int i = 0; i < 90; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            position = b3Body_GetPosition(body);
            rotation = b3Body_GetRotation(body);
        } finally {
            b3DestroyWorld(world);
        }
        assertEquals(1.0f, position.y, 0.01f);
        assertEquals(0.0f, rotation.v.x, 0.01f);
        assertEquals(0.0f, rotation.v.z, 0.01f);
    }

    /**
     * Direct port of upstream WorldTest / EmptyWorld.
     */
    @Test
    void emptyWorldStepsAndBecomesInvalidAfterDestroy() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        assertTrue(b3World_IsValid(world));
        for (int i = 0; i < 60; ++i) {
            b3World_Step(world, 1.0f / 60.0f, 1);
        }
        b3DestroyWorld(world);
        assertFalse(b3World_IsValid(world));
    }

    /**
     * Direct port of upstream WorldTest / DestroyAllBodiesWorld.
     */
    @Test
    void createThenDestroyEveryBodyLeavesZeroCounter() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        assertTrue(b3World_IsValid(world));
        int bodyCount = 10;
        int count = 0;
        boolean creating = true;
        b3BodyId[] bodies = new b3BodyId[bodyCount];
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3HullData cube = b3MakeCubeHull(0.5f).base;
        for (int i = 0; i < 2 * bodyCount + 10; ++i) {
            if (creating) {
                if (count < bodyCount) {
                    bodies[count] = b3CreateBody(world, bodyDef);
                    b3CreateHullShape(bodies[count], b3DefaultShapeDef(), cube);
                    count += 1;
                } else {
                    creating = false;
                }
            } else if (count > 0) {
                b3DestroyBody(bodies[count - 1]);
                bodies[count - 1] = b3_nullBodyId;
                count -= 1;
            }
            b3World_Step(world, 1.0f / 60.0f, 3);
        }
        assertEquals(0, b3World_GetCounters(world).bodyCount);
        b3DestroyWorld(world);
        assertFalse(b3World_IsValid(world));
    }

    /**
     * Direct port of upstream WorldTest / TestIsValid.
     */
    @Test
    void destroyedBodyAndWorldHandlesBecomeInvalid() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        assertTrue(b3World_IsValid(world));
        b3BodyId body1 = b3CreateBody(world, b3DefaultBodyDef());
        b3BodyId body2 = b3CreateBody(world, b3DefaultBodyDef());
        assertTrue(b3Body_IsValid(body1));
        assertTrue(b3Body_IsValid(body2));
        b3DestroyBody(body1);
        assertFalse(b3Body_IsValid(body1));
        b3DestroyBody(body2);
        assertFalse(b3Body_IsValid(body2));
        b3DestroyWorld(world);
        assertFalse(b3World_IsValid(world));
        assertFalse(b3Body_IsValid(body1));
        assertFalse(b3Body_IsValid(body2));
    }

    /**
     * Direct port of upstream WorldTest / TestWorldRecycle.
     */
    @Test
    void worldSlotsRecycleAcrossTheNativeStressLoop() {
        int worldCount = B3_MAX_WORLDS / 2;
        b3WorldId[] worlds = new b3WorldId[worldCount];
        for (int iteration = 0; iteration < 100; ++iteration) {
            try {
                for (int i = 0; i < worldCount; ++i) {
                    worlds[i] = b3CreateWorld(b3DefaultWorldDef());
                    assertTrue(b3World_IsValid(worlds[i]));
                    b3CreateBody(worlds[i], b3DefaultBodyDef());
                }
                for (b3WorldId world : worlds) {
                    for (int step = 0; step < 10; ++step) {
                        b3World_Step(world, 1.0f / 60.0f, 1);
                    }
                }
            } finally {
                for (int i = worldCount - 1; i >= 0; --i) {
                    if (worlds[i] != null && b3World_IsValid(worlds[i])) {
                        b3DestroyWorld(worlds[i]);
                    }
                    if (worlds[i] != null) {
                        assertFalse(b3World_IsValid(worlds[i]));
                    }
                    worlds[i] = null;
                }
            }
        }
    }

    /**
     * Direct port of upstream WorldTest / TestWorldCoverage.
     */
    @Test
    void worldConfigurationSurfaceLinksAndMutates() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            assertTrue(b3World_IsValid(world));
            b3World_EnableSleeping(world, true);
            b3World_EnableSleeping(world, false);
            assertFalse(b3World_IsSleepingEnabled(world));

            b3World_EnableContinuous(world, false);
            b3World_EnableContinuous(world, true);
            assertTrue(b3World_IsContinuousEnabled(world));

            b3World_SetRestitutionThreshold(world, 0.0f);
            b3World_SetRestitutionThreshold(world, 2.0f);
            assertEquals(2.0f, b3World_GetRestitutionThreshold(world));
            b3World_SetHitEventThreshold(world, 0.0f);
            b3World_SetHitEventThreshold(world, 100.0f);
            assertEquals(100.0f, b3World_GetHitEventThreshold(world));

            b3World_SetCustomFilterCallback(world,
                    (b3ShapeId shapeA, b3ShapeId shapeB, Object context) -> {
                        assertNull(context);
                        return true;
                    }, null);
            b3World_SetPreSolveCallback(world,
                    (b3ShapeId shapeA, b3ShapeId shapeB, b3Pos point, b3Vec3 normal, Object context) -> {
                        assertNull(context);
                        return false;
                    }, null);

            b3Vec3 gravity = new b3Vec3(1.0f, 2.0f, 0.0f);
            b3World_SetGravity(world, gravity);
            assertEquals(gravity.x, b3World_GetGravity(world).x);
            assertEquals(gravity.y, b3World_GetGravity(world).y);
            b3World_Explode(world, b3DefaultExplosionDef());
            b3World_SetContactTuning(world, 10.0f, 2.0f, 4.0f);
            b3World_SetMaximumLinearSpeed(world, 10.0f);
            assertEquals(10.0f, b3World_GetMaximumLinearSpeed(world));
            b3World_EnableWarmStarting(world, true);
            assertTrue(b3World_IsWarmStartingEnabled(world));
            assertEquals(0, b3World_GetAwakeBodyCount(world));

            Object userData = new Object();
            b3World_SetUserData(world, userData);
            assertSame(userData, b3World_GetUserData(world));
            b3World_Step(world, 1.0f, 1);
        } finally {
            b3DestroyWorld(world);
        }
    }

    /**
     * Direct port of upstream WorldTest / TestExplosion.
     */
    @Test
    void explosionImpulseIsInvariantAtFarWorldCoordinates() {
        ExplosionResult origin = runExplosion(new b3Pos());
        assertTrue(origin.linearVelocity.x < -1.0e-4f);
        assertEquals(0.0f, origin.linearVelocity.y, 1.0e-6f);
        assertEquals(0.0f, origin.linearVelocity.z, 1.0e-6f);
        assertEquals(0.0f, b3Length(origin.angularVelocity), 1.0e-6f);

        ExplosionResult far = runExplosion(new b3Pos(1.0e7f, 1.0e7f, 1.0e7f));
        assertEquals(origin.linearVelocity.x, far.linearVelocity.x, 1.0e-5f);
        assertEquals(origin.linearVelocity.y, far.linearVelocity.y, 1.0e-5f);
        assertEquals(origin.linearVelocity.z, far.linearVelocity.z, 1.0e-5f);
    }

    /**
     * Direct port of upstream WorldTest / TestSensor.
     */
    @Test
    void bulletSensorCrossingProducesOneBeginAndOneEnd() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef wallDef = b3DefaultBodyDef();
            wallDef.type = b3_staticBody;
            wallDef.position = new b3Pos(1.5f, 11.0f, 0.0f);
            b3BodyId wall = b3CreateBody(world, wallDef);
            b3ShapeDef wallShape = b3DefaultShapeDef();
            wallShape.enableSensorEvents = true;
            b3CreateHullShape(wall, wallShape,
                    b3MakeBoxHull(0.5f, 10.0f, 1.0f).base);

            b3BodyDef bulletDef = b3DefaultBodyDef();
            bulletDef.type = b3_dynamicBody;
            bulletDef.isBullet = true;
            bulletDef.gravityScale = 0.0f;
            bulletDef.position = new b3Pos(7.39814f, 4.0f, 0.0f);
            bulletDef.linearVelocity = new b3Vec3(-20.0f, 0.0f, 0.0f);
            b3BodyId bullet = b3CreateBody(world, bulletDef);
            b3ShapeDef sensorShape = b3DefaultShapeDef();
            sensorShape.isSensor = true;
            sensorShape.enableSensorEvents = true;
            b3CreateSphereShape(bullet, sensorShape,
                    new b3Sphere(new b3Vec3(), 0.1f));

            int beginCount = 0;
            int endCount = 0;
            int stepCount = 0;
            while (b3Body_GetPosition(bullet).x >= -1.0f && stepCount++ < 1000) {
                b3World_Step(world, 1.0f / 60.0f, 4);
                b3SensorEvents events = b3World_GetSensorEvents(world);
                if (events.beginCount > 0) {
                    beginCount += 1;
                }
                if (events.endCount > 0) {
                    endCount += 1;
                }
            }
            assertTrue(b3Body_GetPosition(bullet).x < -1.0f);
            assertEquals(1, beginCount);
            assertEquals(1, endCount);
        } finally {
            b3DestroyWorld(world);
        }
    }

    /**
     * Direct port of upstream WorldTest / TestContactEvents.
     */
    @Test
    void bouncingSphereProducesValidBeginAndEndContactEvents() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef groundDef = b3DefaultBodyDef();
            groundDef.type = b3_staticBody;
            groundDef.position = new b3Pos(0.0f, -0.5f, 0.0f);
            b3BodyId ground = b3CreateBody(world, groundDef);
            b3ShapeId groundShape = b3CreateHullShape(ground, b3DefaultShapeDef(),
                    b3MakeBoxHull(10.0f, 0.5f, 10.0f).base);

            b3BodyDef sphereDef = b3DefaultBodyDef();
            sphereDef.type = b3_dynamicBody;
            sphereDef.position = new b3Pos(0.0f, 5.0f, 0.0f);
            b3BodyId sphereBody = b3CreateBody(world, sphereDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            shapeDef.enableContactEvents = true;
            shapeDef.baseMaterial.restitution = 0.6f;
            b3ShapeId sphereShape = b3CreateSphereShape(sphereBody, shapeDef,
                    new b3Sphere(new b3Vec3(), 0.5f));

            int beginCount = 0;
            int endCount = 0;
            boolean idsChecked = false;
            for (int i = 0; i < 120; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 4);
                b3ContactEvents events = b3World_GetContactEvents(world);
                if (events.beginCount > 0 && !idsChecked) {
                    b3ContactBeginTouchEvent event = events.beginEvents[0];
                    boolean aSphere = sameShape(event.shapeIdA, sphereShape);
                    boolean bSphere = sameShape(event.shapeIdB, sphereShape);
                    boolean aGround = sameShape(event.shapeIdA, groundShape);
                    boolean bGround = sameShape(event.shapeIdB, groundShape);
                    assertTrue(aSphere && bGround || aGround && bSphere);
                    assertTrue(b3Contact_IsValid(event.contactId));
                    idsChecked = true;
                }
                beginCount += events.beginCount;
                endCount += events.endCount;
            }
            assertTrue(idsChecked);
            assertTrue(beginCount >= 1);
            assertTrue(endCount >= 1);
        } finally {
            b3DestroyWorld(world);
        }
    }

    /**
     * Direct port of upstream WorldTest / TestHitEvents.
     */
    @Test
    void fastSphereHitReportsSpeedNormalAndMaterial() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.hitEventThreshold = 1.0f;
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyDef groundDef = b3DefaultBodyDef();
            groundDef.type = b3_staticBody;
            groundDef.position = new b3Pos(0.0f, -0.5f, 0.0f);
            b3BodyId ground = b3CreateBody(world, groundDef);
            b3CreateHullShape(ground, b3DefaultShapeDef(),
                    b3MakeBoxHull(10.0f, 0.5f, 10.0f).base);

            b3BodyDef sphereDef = b3DefaultBodyDef();
            sphereDef.type = b3_dynamicBody;
            sphereDef.gravityScale = 0.0f;
            sphereDef.position = new b3Pos(0.0f, 2.0f, 0.0f);
            sphereDef.linearVelocity = new b3Vec3(0.0f, -30.0f, 0.0f);
            b3BodyId sphere = b3CreateBody(world, sphereDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            shapeDef.enableHitEvents = true;
            shapeDef.baseMaterial.userMaterialId = 7;
            b3CreateSphereShape(sphere, shapeDef,
                    new b3Sphere(new b3Vec3(), 0.5f));

            int hitCount = 0;
            float capturedSpeed = 0.0f;
            long materialA = 0;
            long materialB = 0;
            b3Vec3 normal = new b3Vec3();
            for (int i = 0; i < 30; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 4);
                b3ContactEvents events = b3World_GetContactEvents(world);
                if (events.hitCount > 0 && hitCount == 0) {
                    b3ContactHitEvent hit = events.hitEvents[0];
                    capturedSpeed = hit.approachSpeed;
                    normal = hit.normal;
                    materialA = hit.userMaterialIdA;
                    materialB = hit.userMaterialIdB;
                }
                hitCount += events.hitCount;
            }
            assertTrue(hitCount >= 1);
            assertTrue(capturedSpeed > 1.0f);
            assertEquals(0.0f, normal.x, 0.01f);
            assertEquals(0.0f, normal.z, 0.01f);
            assertTrue(materialA == 7 || materialB == 7);
        } finally {
            b3DestroyWorld(world);
        }
    }

    /**
     * Direct port of upstream WorldTest / TestCompoundHitEvents.
     */
    @Test
    void compoundHitUsesTheStruckChildMaterial() {
        long materialHullA = 11;
        long materialHullB = 22;
        long sphereMaterial = 99;
        float hullCenterX = 3.0f;
        for (int side = 0; side < 2; ++side) {
            long expectedHullMaterial = side == 0 ? materialHullA : materialHullB;
            float spawnX = side == 0 ? -hullCenterX : hullCenterX;
            b3WorldDef worldDef = b3DefaultWorldDef();
            worldDef.hitEventThreshold = 1.0f;
            b3WorldId world = b3CreateWorld(worldDef);
            b3CompoundData compound = null;
            try {
                b3CompoundHullDef hullA = new b3CompoundHullDef();
                hullA.hull = b3MakeBoxHull(1.0f, 1.0f, 1.0f).base;
                hullA.transform = new b3Transform(
                        new b3Vec3(-hullCenterX, 0.0f, 0.0f), b3Quat_identity);
                hullA.material.userMaterialId = materialHullA;
                b3CompoundHullDef hullB = new b3CompoundHullDef();
                hullB.hull = b3MakeBoxHull(1.0f, 1.0f, 1.0f).base;
                hullB.transform = new b3Transform(
                        new b3Vec3(hullCenterX, 0.0f, 0.0f), b3Quat_identity);
                hullB.material.userMaterialId = materialHullB;
                b3CompoundDef compoundDef = new b3CompoundDef();
                compoundDef.hulls = new b3CompoundHullDef[] { hullA, hullB };
                compoundDef.hullCount = 2;
                compound = b3CreateCompound(compoundDef);
                assertNotNull(compound);

                b3BodyDef staticDef = b3DefaultBodyDef();
                staticDef.type = b3_staticBody;
                b3BodyId compoundBody = b3CreateBody(world, staticDef);
                b3CreateCompoundShape(compoundBody, b3DefaultShapeDef(), compound);

                b3BodyDef sphereDef = b3DefaultBodyDef();
                sphereDef.type = b3_dynamicBody;
                sphereDef.gravityScale = 0.0f;
                sphereDef.position = new b3Pos(spawnX, 3.0f, 0.0f);
                sphereDef.linearVelocity = new b3Vec3(0.0f, -30.0f, 0.0f);
                b3BodyId sphereBody = b3CreateBody(world, sphereDef);
                b3ShapeDef sphereShape = b3DefaultShapeDef();
                sphereShape.density = 1.0f;
                sphereShape.enableHitEvents = true;
                sphereShape.baseMaterial.userMaterialId = sphereMaterial;
                b3CreateSphereShape(sphereBody, sphereShape,
                        new b3Sphere(new b3Vec3(), 0.5f));

                int hitCount = 0;
                long capturedA = 0;
                long capturedB = 0;
                for (int i = 0; i < 30; ++i) {
                    b3World_Step(world, 1.0f / 60.0f, 4);
                    b3ContactEvents events = b3World_GetContactEvents(world);
                    if (events.hitCount > 0 && hitCount == 0) {
                        capturedA = events.hitEvents[0].userMaterialIdA;
                        capturedB = events.hitEvents[0].userMaterialIdB;
                    }
                    hitCount += events.hitCount;
                }
                assertTrue(hitCount >= 1);
                assertTrue(capturedA == sphereMaterial || capturedB == sphereMaterial);
                assertTrue(capturedA == expectedHullMaterial
                        || capturedB == expectedHullMaterial);
            } finally {
                b3DestroyWorld(world);
                if (compound != null) {
                    b3DestroyCompound(compound);
                }
            }
        }
    }

    /**
     * Direct port of upstream WorldTest / TestMeshDrop.
     */
    @Test
    void meshDropFixtureSleepsBeforeTheNativeStepLimit() {
        try (SampleScene scene = MeshDropUnitTest.createScene()) {
            int stepIndex = 0;
            int stepLimit = 400;
            while (stepIndex < stepLimit) {
                scene.step();
                if (b3World_GetBodyEvents(scene.worldId()).moveCount == 0) {
                    break;
                }
                stepIndex += 1;
            }
            assertTrue(stepIndex < stepLimit, "stepIndex=" + stepIndex);
        }
    }

    /**
     * Direct port of upstream WorldTest / EnableSleepFlagSyncTest.
     */
    @Test
    void enablingSleepAfterCreationSurvivesTheNextStep() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.enableSleep = false;
            b3BodyId body = b3CreateBody(world, bodyDef);
            assertFalse(b3Body_IsSleepEnabled(body));

            b3Body_EnableSleep(body, true);
            assertTrue(b3Body_IsSleepEnabled(body));
            b3World_Step(world, 1.0f / 60.0f, 4);
            assertTrue(b3Body_IsSleepEnabled(body));
        } finally {
            b3DestroyWorld(world);
        }
    }

    /**
     * Direct port of upstream WorldTest / SetBulletDriftTest.
     */
    @Test
    void bulletFlagSurvivesSubsequentMotionLockSynchronization() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.isBullet = false;
            b3BodyId enabled = b3CreateBody(world, bodyDef);
            assertFalse(b3Body_IsBullet(enabled));
            b3Body_SetBullet(enabled, true);
            assertTrue(b3Body_IsBullet(enabled));
            b3Body_SetFixedRotation(enabled, true);
            assertTrue(b3Body_IsBullet(enabled));

            bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.isBullet = true;
            b3BodyId disabled = b3CreateBody(world, bodyDef);
            assertTrue(b3Body_IsBullet(disabled));
            b3Body_SetBullet(disabled, false);
            assertFalse(b3Body_IsBullet(disabled));
            b3Body_SetFixedRotation(disabled, true);
            assertFalse(b3Body_IsBullet(disabled));
        } finally {
            b3DestroyWorld(world);
        }
    }

    /**
     * Direct port of upstream WorldTest / EnableSleepNoopUnlockTest.
     */
    @Test
    void noOpSleepEnableDoesNotBlockTheNextMutation() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.enableSleep = true;
            b3BodyId body = b3CreateBody(world, bodyDef);

            b3Body_EnableSleep(body, true);
            b3Body_EnableSleep(body, false);
            assertFalse(b3Body_IsSleepEnabled(body));
        } finally {
            b3DestroyWorld(world);
        }
    }

    /**
     * Direct port of upstream WorldTest / EnableContactRecyclingTest.
     */
    @Test
    void contactRecyclingCreationAndRuntimeFlagsStaySynchronized() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            b3BodyId bodyA = b3CreateBody(world, bodyDef);
            assertTrue(b3Body_IsContactRecyclingEnabled(bodyA));
            b3Body_EnableContactRecycling(bodyA, false);
            assertFalse(b3Body_IsContactRecyclingEnabled(bodyA));
            b3Body_EnableContactRecycling(bodyA, true);
            assertTrue(b3Body_IsContactRecyclingEnabled(bodyA));

            bodyDef.enableContactRecycling = false;
            b3BodyId bodyB = b3CreateBody(world, bodyDef);
            assertFalse(b3Body_IsContactRecyclingEnabled(bodyB));
            b3World_Step(world, 1.0f / 60.0f, 4);
            assertTrue(b3Body_IsContactRecyclingEnabled(bodyA));
            assertFalse(b3Body_IsContactRecyclingEnabled(bodyB));
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static boolean sameShape(b3ShapeId a, b3ShapeId b) {
        return a.index1 == b.index1 && a.world0 == b.world0
                && a.generation == b.generation;
    }

    private static ExplosionResult runExplosion(b3Pos base) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = base;
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(body, b3DefaultShapeDef(),
                    new b3Sphere(new b3Vec3(), 1.0f));
            b3ExplosionDef explosion = b3DefaultExplosionDef();
            explosion.position = b3OffsetPos(base, new b3Vec3(3.0f, 0.0f, 0.0f));
            explosion.radius = 5.0f;
            explosion.falloff = 0.0f;
            explosion.impulsePerArea = 10.0f;
            b3World_Explode(world, explosion);
            return new ExplosionResult(
                    b3Body_GetLinearVelocity(body), b3Body_GetAngularVelocity(body));
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static final class ExplosionResult {
        final b3Vec3 linearVelocity;
        final b3Vec3 angularVelocity;

        ExplosionResult(b3Vec3 linearVelocity, b3Vec3 angularVelocity) {
            this.linearVelocity = linearVelocity;
            this.angularVelocity = angularVelocity;
        }
    }
}
