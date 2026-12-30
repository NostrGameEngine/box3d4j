package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Body_ApplyLinearImpulseToCenter;
import static org.ngengine.box3d4j.B3.b3Body_GetInverseMass;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalCenter;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalCenterOfMass;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalRotationalInertia;
import static org.ngengine.box3d4j.B3.b3Body_GetMass;
import static org.ngengine.box3d4j.B3.b3Body_GetName;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetShapes;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenter;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenterOfMass;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldInverseRotationalInertia;
import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetMassData;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3RecPlayer_Create;
import static org.ngengine.box3d4j.B3.b3RecPlayer_Destroy;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetBodyId;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_HasDiverged;
import static org.ngengine.box3d4j.B3.b3RecPlayer_IsAtEnd;
import static org.ngengine.box3d4j.B3.b3RecPlayer_IsAtPreStep;
import static org.ngengine.box3d4j.B3.b3RecPlayer_StepFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_SubStepFrame;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Shape_GetName;
import static org.ngengine.box3d4j.B3.b3Shape_SetName;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Focused executable ports for API additions on upstream main after v0.1.0.
 */
final class CurrentUpstreamDeltaTest {
    private static b3Matrix3 diagonalInertia() {
        return new b3Matrix3(new b3Vec3(2.0f, 0.0f, 0.0f),
                new b3Vec3(0.0f, 4.0f, 0.0f), new b3Vec3(0.0f, 0.0f, 8.0f));
    }

    @Test
    void shapeNamesFlagsAndRenamedBodyAccessorsMatchCurrentApi() {
        b3ShapeDef defaultDef = b3DefaultShapeDef();
        assertTrue(defaultDef.enableSpeculativeContact);
        assertNull(defaultDef.name);

        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.name = "a_very_long_body_name_that_is_not_truncated_anymore";
            b3BodyId body = b3CreateBody(world, bodyDef);

            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.name = "shape_from_definition";
            shapeDef.enableSpeculativeContact = false;
            b3ShapeId shape = b3CreateSphereShape(body, shapeDef,
                    new b3Sphere(new b3Vec3(), 0.5f));

            assertEquals(bodyDef.name, b3Body_GetName(body));
            assertEquals(shapeDef.name, b3Shape_GetName(shape));
            b3Shape_SetName(shape, "a_very_long_shape_name_that_is_not_truncated_anymore");
            assertEquals("a_very_long_shape_name_that_is_not_truncated_anymore",
                    b3Shape_GetName(shape));
            b3Shape_SetName(shape, null);
            assertEquals("", b3Shape_GetName(shape));

            assertEquals(b3Body_GetLocalCenterOfMass(body).x,
                    b3Body_GetLocalCenter(body).x);
            assertEquals(b3Body_GetWorldCenterOfMass(body).x,
                    b3Body_GetWorldCenter(body).x);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void shapeNamesRoundTripThroughDefinitionAndSetNameOpcode() {
        b3Recording recording = b3CreateRecording(0);
        b3WorldId source = b3CreateWorld(b3DefaultWorldDef());
        b3RecPlayer player = null;
        try {
            b3World_StartRecording(source, recording);
            String[] expected = { "def", "set", "abcdefghijklmnopqrstuvwxyz" };
            for (int i = 0; i < expected.length; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos(3.0f * i, 5.0f, 0.0f);
                b3BodyId body = b3CreateBody(source, bodyDef);
                b3ShapeDef shapeDef = b3DefaultShapeDef();
                shapeDef.density = 1.0f;
                if (i != 1) {
                    shapeDef.name = expected[i];
                }
                b3ShapeId shape = b3CreateSphereShape(body, shapeDef,
                        new b3Sphere(new b3Vec3(), 0.5f));
                if (i == 1) {
                    b3Shape_SetName(shape, expected[i]);
                }
            }
            b3World_Step(source, 1.0f / 60.0f, 4);
            b3World_StopRecording(source);

            byte[] data = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(data, data.length, 1));
            player = b3RecPlayer_Create(data, data.length, 1);
            assertNotNull(player);
            while (b3RecPlayer_StepFrame(player)) {
            }
            assertFalse(b3RecPlayer_HasDiverged(player));
            for (int i = 0; i < expected.length; ++i) {
                b3BodyId body = b3RecPlayer_GetBodyId(player, i);
                b3ShapeId[] shapes = new b3ShapeId[1];
                assertEquals(1, b3Body_GetShapes(body, shapes, 1));
                assertEquals(expected[i], b3Shape_GetName(shapes[0]));
            }
        } finally {
            if (player != null) {
                b3RecPlayer_Destroy(player);
            }
            b3DestroyWorld(source);
            b3DestroyRecording(recording);
        }
    }

    @Test
    void stagedReplayParksAtCreationPoseBeforeTheRecordedStep() {
        b3Recording recording = b3CreateRecording(0);
        b3WorldId source = b3CreateWorld(b3DefaultWorldDef());
        b3RecPlayer player = null;
        try {
            b3World_StartRecording(source, recording);
            for (int i = 0; i < 3; ++i) {
                b3World_Step(source, 1.0f / 60.0f, 4);
            }

            b3Pos spawn = new b3Pos(1.0f, 20.0f, -2.0f);
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = spawn.copy();
            b3BodyId body = b3CreateBody(source, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            b3CreateSphereShape(body, shapeDef, new b3Sphere(new b3Vec3(), 0.5f));
            b3Body_ApplyLinearImpulseToCenter(body, new b3Vec3(5.0f, 0.0f, 0.0f), true);
            b3World_Step(source, 1.0f / 60.0f, 4);
            b3World_StopRecording(source);

            byte[] data = b3Recording_GetData(recording);
            player = b3RecPlayer_Create(data, data.length, 1);
            assertNotNull(player);
            while (!b3RecPlayer_IsAtEnd(player) && !b3RecPlayer_IsAtPreStep(player)) {
                b3RecPlayer_SubStepFrame(player);
            }
            assertTrue(b3RecPlayer_IsAtPreStep(player));
            assertEquals(3, b3RecPlayer_GetFrame(player));
            b3Pos parked = b3Body_GetPosition(b3RecPlayer_GetBodyId(player, 0));
            assertEquals(spawn.x, parked.x, 1.0e-4);
            assertEquals(spawn.y, parked.y, 1.0e-4);
            assertEquals(spawn.z, parked.z, 1.0e-4);

            b3RecPlayer_SubStepFrame(player);
            assertEquals(4, b3RecPlayer_GetFrame(player));
            assertFalse(b3RecPlayer_IsAtPreStep(player));
            assertTrue(b3Body_GetPosition(b3RecPlayer_GetBodyId(player, 0)).x > spawn.x);
        } finally {
            if (player != null) {
                b3RecPlayer_Destroy(player);
            }
            b3DestroyWorld(source);
            b3DestroyRecording(recording);
        }
    }

    @Test
    void setMassDataUpdatesCenterVelocityAndWorldInverseInertia() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3Body_SetLinearVelocity(body, new b3Vec3(1.0f, -2.0f, 3.0f));
            b3Body_SetAngularVelocity(body, new b3Vec3(1.0f, 2.0f, 4.0f));

            b3MassData massData = new b3MassData();
            massData.mass = 3.0f;
            massData.center = new b3Vec3(0.5f, 0.25f, 0.125f);
            massData.inertia = diagonalInertia();
            b3Body_SetMassData(body, massData);

            b3Vec3 worldDelta = b3RotateVector(bodyDef.rotation, massData.center);
            b3Vec3 expectedVelocity = b3Add(new b3Vec3(1.0f, -2.0f, 3.0f),
                    b3Cross(new b3Vec3(1.0f, 2.0f, 4.0f), worldDelta));
            b3Vec3 velocity = b3Body_GetLinearVelocity(body);
            assertEquals(expectedVelocity.x, velocity.x, 1.0e-6f);
            assertEquals(expectedVelocity.y, velocity.y, 1.0e-6f);
            assertEquals(expectedVelocity.z, velocity.z, 1.0e-6f);

            b3Matrix3 inverseWorld = b3Body_GetWorldInverseRotationalInertia(body);
            assertEquals(0.25f, inverseWorld.cx.x, 1.0e-4f);
            assertEquals(0.5f, inverseWorld.cy.y, 1.0e-4f);
            assertEquals(0.125f, inverseWorld.cz.z, 1.0e-4f);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void fixedRotationZerosSuppliedAngularInertiaButKeepsMass() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.fixedRotation = true;
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3MassData massData = new b3MassData();
            massData.mass = 5.0f;
            massData.inertia = diagonalInertia();
            b3Body_SetMassData(body, massData);

            assertEquals(5.0f, b3Body_GetMass(body));
            assertEquals(0.2f, b3Body_GetInverseMass(body));
            b3Matrix3 inertia = b3Body_GetLocalRotationalInertia(body);
            assertEquals(2.0f, inertia.cx.x);
            assertEquals(4.0f, inertia.cy.y);
            assertEquals(8.0f, inertia.cz.z);
        } finally {
            b3DestroyWorld(world);
        }
    }
}
