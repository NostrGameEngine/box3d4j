package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class DenseMeshSupportTest {
    @Test
    void aWideBodyKeepsSupportAcrossMoreThanTheNativeTriangleCacheCapacity() {
        b3MeshData mesh = b3CreateGridMesh(64, 64, .01f, 1, true);
        b3WorldDef worldDef = b3DefaultWorldDef();
        b3WorldId world = b3CreateWorld(worldDef);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId floor = b3CreateBody(world, b3DefaultBodyDef());
            b3CreateMeshShape(floor, b3DefaultShapeDef(), mesh, new b3Vec3(1, 1, 1));
            b3BodyDef definition = b3DefaultBodyDef();
            definition.type = b3_dynamicBody;
            definition.position = new b3Pos(0, .25f, 0);
            b3BodyId body = b3CreateBody(world, definition);
            b3CreateHullShape(body, b3DefaultShapeDef(), b3MakeBoxHull(.4f, .035f, .26f).base);
            for (int step = 0; step < 480; step++) {
                if (step == 80) {
                    b3World_StartRecording(world, recording);
                }
                b3World_Step(world, 1f / 240, 2);
                if (step == 90) {
                    b3World_StopRecording(world);
                }
            }
            byte[] capture = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(capture, capture.length, 1),
                    "Dense contact snapshot must round-trip");
            b3Pos position = b3Body_GetPosition(body);
            assertTrue(position.y > .025f, "Dense flat floor lost support: " + position.y);
            assertEquals(0, position.x, .025f, "A flat floor must not launch a centered body sideways");
            assertEquals(0, position.z, .025f, "A flat floor must not launch a centered body sideways");
            assertTrue(b3Length(b3Body_GetLinearVelocity(body)) < .05f, "The supported body must settle");
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
            b3DestroyMesh(mesh);
        }
    }
}
