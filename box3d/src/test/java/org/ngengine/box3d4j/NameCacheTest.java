package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetName;
import static org.ngengine.box3d4j.B3.b3Body_GetShapes;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3RecPlayer_Create;
import static org.ngengine.box3d4j.B3.b3RecPlayer_Destroy;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetWorldId;
import static org.ngengine.box3d4j.B3.b3RecPlayer_HasDiverged;
import static org.ngengine.box3d4j.B3.b3RecPlayer_SeekFrame;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3Shape_GetName;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * One-to-one executable port of current upstream test_name_cache.c.
 */
final class NameCacheTest {
    private static final String[] BODY_NAMES = {
            "crate", "barrel", "crate",
            "a_very_long_body_name_that_exceeds_any_inline_name_buffer"
    };
    private static final String[] SHAPE_NAMES = {
            "box_hull", "box_hull", "crate",
            "a_very_long_shape_name_that_never_fit_the_old_inline_buffer"
    };

    @Test
    void cacheUnitDeduplicatesAndSupportsArbitraryLength() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef empty = b3DefaultBodyDef();
            empty.name = "";
            assertEquals("", b3Body_GetName(b3CreateBody(world, empty)));

            buildNamedScene(world);
            assertEquals(5, B3WorldPort.getNameCountForTest(world));
            checkNames(world, 1);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void namesRoundTripThroughSnapshotSeededRecording() {
        b3Recording recording = b3CreateRecording(0);
        b3WorldId source = b3CreateWorld(b3DefaultWorldDef());
        b3RecPlayer player = null;
        try {
            buildNamedScene(source);
            b3World_StartRecording(source, recording);
            for (int i = 0; i < 20; ++i) {
                b3World_Step(source, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(source);

            byte[] bytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(bytes, bytes.length, 1));
            player = b3RecPlayer_Create(bytes, bytes.length, 1);
            assertNotNull(player);
            b3RecPlayer_SeekFrame(player, 20);
            assertFalse(b3RecPlayer_HasDiverged(player));
            checkNames(b3RecPlayer_GetWorldId(player), 0);
        } finally {
            if (player != null) {
                b3RecPlayer_Destroy(player);
            }
            b3DestroyWorld(source);
            b3DestroyRecording(recording);
        }
    }

    @Test
    void rollbackPreservesNamesAcrossKeyframes() {
        b3Recording recording = b3CreateRecording(0);
        b3WorldId source = b3CreateWorld(b3DefaultWorldDef());
        b3RecPlayer player = null;
        try {
            buildNamedScene(source);
            for (int i = 0; i < 10; ++i) {
                b3World_Step(source, 1.0f / 60.0f, 4);
            }
            b3World_StartRecording(source, recording);
            for (int i = 0; i < 80; ++i) {
                b3World_Step(source, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(source);

            byte[] bytes = b3Recording_GetData(recording);
            player = b3RecPlayer_Create(bytes, bytes.length, 1);
            assertNotNull(player);
            b3RecPlayer_SeekFrame(player, 80);
            for (int target : new int[] { 10, 60, 5, 70, 1, 40 }) {
                b3RecPlayer_SeekFrame(player, target);
                assertEquals(target, b3RecPlayer_GetFrame(player));
                assertFalse(b3RecPlayer_HasDiverged(player));
                checkNames(b3RecPlayer_GetWorldId(player), 0);
            }
        } finally {
            if (player != null) {
                b3RecPlayer_Destroy(player);
            }
            b3DestroyWorld(source);
            b3DestroyRecording(recording);
        }
    }

    private static void buildNamedScene(b3WorldId world) {
        for (int i = 0; i < BODY_NAMES.length; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(0.0f, 1.0f + 1.1f * i, 0.0f);
            bodyDef.name = BODY_NAMES[i];
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            shapeDef.name = SHAPE_NAMES[i];
            b3CreateSphereShape(body, shapeDef, new b3Sphere(new b3Vec3(), 0.5f));
        }
    }

    private static void checkNames(b3WorldId world, int bodyOffset) {
        for (int i = 0; i < BODY_NAMES.length; ++i) {
            b3BodyId body = new b3BodyId(i + bodyOffset + 1, world.index1 - 1, 1);
            assertTrue(b3Body_IsValid(body));
            assertEquals(BODY_NAMES[i], b3Body_GetName(body));
            b3ShapeId[] shapes = new b3ShapeId[1];
            assertEquals(1, b3Body_GetShapes(body, shapes, 1));
            assertEquals(SHAPE_NAMES[i], b3Shape_GetName(shapes[0]));
        }
    }
}
