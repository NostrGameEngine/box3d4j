package org.ngengine.box3d4j.debugger;

import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3World_IsValid;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.ngengine.box3d4j.b3WorldId;
import org.junit.jupiter.api.Test;

final class RecordingPlaybackControllerTest {
    @Test
    void captureCanBeSteppedSoughtAndClosedWithoutDestroyingTheLiveWorld() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        RecordingPlaybackController controller = new RecordingPlaybackController();
        try {
            controller.startCapture(world);
            assertTrue(controller.isCapturing());
            b3World_Step(world, 1.0f / 60.0f, 4);
            b3World_Step(world, 1.0f / 60.0f, 4);
            b3World_Step(world, 1.0f / 60.0f, 4);
            controller.stopCapture();

            assertFalse(controller.isCapturing());
            assertTrue(controller.hasRecording());
            assertTrue(controller.recordingSize() > 0);
            assertTrue(controller.enterPlayback(2));
            assertTrue(controller.isPlayingBack());
            assertEquals(3, controller.frameCount());
            assertTrue(b3World_IsValid(controller.worldId()));

            assertTrue(controller.stepFrame());
            assertEquals(1, controller.frame());
            controller.seekFrame(3);
            assertEquals(3, controller.frame());
            assertTrue(controller.isAtEnd());
            assertFalse(controller.hasDiverged());

            controller.leavePlayback();
            assertFalse(controller.isPlayingBack());
            assertTrue(b3World_IsValid(world));
        } finally {
            controller.clear(world);
            b3DestroyWorld(world);
        }
    }
}
