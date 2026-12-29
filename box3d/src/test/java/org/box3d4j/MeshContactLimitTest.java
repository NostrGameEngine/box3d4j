package org.box3d4j;

import static org.box3d4j.B3.B3_MAX_MESH_CONTACT_TRIANGLES;
import static org.box3d4j.B3.b3Body_GetPosition;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateGridMesh;
import static org.box3d4j.B3.b3CreateHeightField;
import static org.box3d4j.B3.b3CreateHeightFieldShape;
import static org.box3d4j.B3.b3CreateHullShape;
import static org.box3d4j.B3.b3CreateMeshShape;
import static org.box3d4j.B3.b3CreatePlayer;
import static org.box3d4j.B3.b3CreateRecording;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyHeightField;
import static org.box3d4j.B3.b3DestroyMesh;
import static org.box3d4j.B3.b3DestroyPlayer;
import static org.box3d4j.B3.b3DestroyRecording;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3MakeBoxHull;
import static org.box3d4j.B3.b3RecPlayer_GetFrame;
import static org.box3d4j.B3.b3RecPlayer_GetKeyframeBytes;
import static org.box3d4j.B3.b3RecPlayer_GetWorldId;
import static org.box3d4j.B3.b3RecPlayer_HasDiverged;
import static org.box3d4j.B3.b3RecPlayer_SeekFrame;
import static org.box3d4j.B3.b3RecPlayer_SetKeyframePolicy;
import static org.box3d4j.B3.b3RecPlayer_StepFrame;
import static org.box3d4j.B3.b3Recording_GetData;
import static org.box3d4j.B3.b3ValidateReplay;
import static org.box3d4j.B3.b3World_StartRecording;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3World_StopRecording;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class MeshContactLimitTest {
    @Test
    void eachWorldUsesItsOwnLimitForMeshesAndHeightFields() {
        b3WorldDef definition = b3DefaultWorldDef();
        assertFalse(definition.enableDynamicMeshContacts);
        definition.enableDynamicMeshContacts = true;
        b3WorldId dynamicWorld = b3CreateWorld(definition);
        definition.enableDynamicMeshContacts = false;
        b3WorldId cappedWorld = b3CreateWorld(definition);
        b3MeshData mesh = b3CreateGridMesh(64, 64, .01f, 1, true);
        b3HeightFieldDef heightDef = new b3HeightFieldDef();
        heightDef.countX = heightDef.countZ = 65;
        heightDef.heights = new float[65 * 65];
        heightDef.materialIndices = new byte[64 * 64];
        heightDef.scale = new b3Vec3(.01f, 1, .01f);
        heightDef.globalMinimumHeight = -1;
        heightDef.globalMaximumHeight = 1;
        b3HeightFieldData height = b3CreateHeightField(heightDef);
        try {
            for (boolean heightField : new boolean[] { false, true }) {
                b3WorldId[] worlds = { dynamicWorld, cappedWorld };
                int[] terrainShapes = new int[worlds.length];
                for (int i = 0; i < worlds.length; i++) {
                    b3WorldId world = worlds[i];
                    b3BodyDef groundDef = b3DefaultBodyDef();
                    groundDef.position = new b3Pos(heightField ? 2 : 0, 0, 0);
                    b3BodyId ground = b3CreateBody(world, groundDef);
                    b3ShapeId terrain = heightField
                            ? b3CreateHeightFieldShape(ground, b3DefaultShapeDef(), height)
                            : b3CreateMeshShape(ground, b3DefaultShapeDef(), mesh, new b3Vec3(1, 1, 1));
                    terrainShapes[i] = terrain.index1 - 1;
                    b3BodyDef bodyDef = b3DefaultBodyDef();
                    bodyDef.type = b3_dynamicBody;
                    bodyDef.position = new b3Pos(heightField ? 2.32f : 0, .035f, heightField ? .32f : 0);
                    b3BodyId body = b3CreateBody(world, bodyDef);
                    b3CreateHullShape(body, b3DefaultShapeDef(), b3MakeBoxHull(.4f, .035f, .26f).base);
                }
                b3World_Step(dynamicWorld, 1f / 240, 2);
                b3World_Step(cappedWorld, 1f / 240, 2);
                int dynamicCount = B3WorldPort.getContactsForTest(dynamicWorld).stream()
                        .map((b3ContactId contact) -> B3WorldPort.getMeshContactStateForTest(contact, 0))
                        .filter((int[] state) -> state[0] == terrainShapes[0] || state[1] == terrainShapes[0])
                        .mapToInt((int[] state) -> state[9]).max().orElse(0);
                int cappedCount = B3WorldPort.getContactsForTest(cappedWorld).stream()
                        .map((b3ContactId contact) -> B3WorldPort.getMeshContactStateForTest(contact, 0))
                        .filter((int[] state) -> state[0] == terrainShapes[1] || state[1] == terrainShapes[1])
                        .mapToInt((int[] state) -> state[9]).max().orElse(0);
                assertTrue(dynamicCount > B3_MAX_MESH_CONTACT_TRIANGLES, "dynamic cache: " + dynamicCount);
                assertEquals(B3_MAX_MESH_CONTACT_TRIANGLES, cappedCount);
            }
        } finally {
            b3DestroyWorld(dynamicWorld);
            b3DestroyWorld(cappedWorld);
            b3DestroyMesh(mesh);
            b3DestroyHeightField(height);
        }
    }

    @Test
    void bothModesSurviveRecordingAndReplay() {
        verifyRecordedMode(false);
        verifyRecordedMode(true);
    }

    private static void verifyRecordedMode(boolean dynamicContacts) {
        b3WorldDef definition = b3DefaultWorldDef();
        definition.enableDynamicMeshContacts = dynamicContacts;
        b3WorldId world = b3CreateWorld(definition);
        b3MeshData mesh = b3CreateGridMesh(64, 64, .01f, 1, true);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId floor = b3CreateBody(world, b3DefaultBodyDef());
            b3CreateMeshShape(floor, b3DefaultShapeDef(), mesh, new b3Vec3(1, 1, 1));
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(0, .25f, 0);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateHullShape(body, b3DefaultShapeDef(), b3MakeBoxHull(.4f, .035f, .26f).base);
            b3World_StartRecording(world, recording);
            for (int step = 0; step < 200; step++) {
                b3World_Step(world, 1f / 240, 2);
            }
            b3World_StopRecording(world);
            byte[] capture = b3Recording_GetData(recording);
            if (dynamicContacts) {
                assertTrue(b3Body_GetPosition(body).y > .025f, "The extended query must keep support");
            } else {
                assertTrue(b3Body_GetPosition(body).y < 0, "The native cap reproduces the missing support");
            }
            assertEquals(dynamicContacts ? 32 : 0, capture[B3RecordingPort.B3_REC_HEADER_SIZE + 112] & 32);
            assertTrue(b3ValidateReplay(capture, capture.length, 1), "The selected mode must survive replay");
            byte[] wrongMode = capture.clone();
            wrongMode[B3RecordingPort.B3_REC_HEADER_SIZE + 112] ^= 32;
            assertFalse(b3ValidateReplay(wrongMode, wrongMode.length, 1),
                    "This fixture must distinguish both modes");
            b3RecPlayer player = b3CreatePlayer(capture, capture.length, 1);
            assertNotNull(player);
            try {
                b3RecPlayer_SetKeyframePolicy(player, 64L * 1024 * 1024, 8);
                for (int frame = 0; frame < 100; frame++) {
                    assertTrue(b3RecPlayer_StepFrame(player));
                }
                assertTrue(b3RecPlayer_GetKeyframeBytes(player) > 0);
                b3RecPlayer_SeekFrame(player, 40);
                assertEquals(40, b3RecPlayer_GetFrame(player));
                b3Recording registry = b3CreateRecording(64);
                try {
                    byte[] snapshot = B3WorldPort.getRecordingSnapshotForTest(b3RecPlayer_GetWorldId(player),
                            registry);
                    assertEquals(dynamicContacts ? 32 : 0, snapshot[112] & 32,
                            "A restored keyframe must keep the selected contact mode");
                } finally {
                    b3DestroyRecording(registry);
                }
                while (b3RecPlayer_StepFrame(player)) {
                }
                assertFalse(b3RecPlayer_HasDiverged(player));
            } finally {
                b3DestroyPlayer(player);
            }
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
            b3DestroyMesh(mesh);
        }
    }
}
