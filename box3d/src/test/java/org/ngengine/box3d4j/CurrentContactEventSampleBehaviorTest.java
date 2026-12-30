package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetMassData;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3World_GetAwakeBodyCount;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_SetWorkerCount;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.ngengine.box3d4j.samples.ContactEvent;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

/**
 * Native idle spawning, pickup of all three debris shapes and wall shedding, including mass updates.
 */
final class CurrentContactEventSampleBehaviorTest {
    @Test
    void nativeContactEventTracesMatchWithOneWorker() throws Exception {
        verify(1);
    }

    @Test
    void nativeContactEventTracesMatchWithFourWorkers() throws Exception {
        verify(4);
    }

    private static void verify(int workers) throws Exception {
        ByteBuffer expected;
        try (InputStream input = CurrentContactEventSampleBehaviorTest.class
                .getResourceAsStream("current-contact-event.bin")) {
            assertNotNull(input);
            expected = ByteBuffer.wrap(input.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        for (int scenario = 0; scenario < 2; ++scenario) {
            try (SampleScene scene = ContactEvent.createScene()) {
                b3World_SetWorkerCount(scene.worldId(), workers);
                b3BodyId[] debris = new b3BodyId[3];
                if (scenario == 1) {
                    SampleControl spawn = scene.controls().stream().filter(c -> c.id.equals("spawn"))
                            .findFirst().orElseThrow();
                    for (int i = 0; i < 3; ++i) {
                        spawn.activate();
                    }
                    for (int i = 0; i < 3; ++i) {
                        debris[i] = B3WorldPort.getBodyIdForTest(scene.worldId(), 3 + i);
                    }
                }
                for (int frame = 0; frame <= 360; ++frame) {
                    if (frame == 0 || frame == 1 || frame == 10 || frame == 30 || frame == 60 || frame == 180
                            || frame == 360) {
                        String context = "scenario=" + scenario + " frame=" + frame + " workers=" + workers;
                        b3Counters counters = b3World_GetCounters(scene.worldId());
                        for (int value : new int[] { frame, counters.bodyCount, counters.shapeCount,
                                counters.jointCount, counters.contactCount,
                                b3World_GetAwakeBodyCount(scene.worldId()) }) {
                            integer(expected, value, context);
                        }
                        for (int index = 0, live = 0; live < counters.bodyCount; ++index) {
                            b3BodyId id;
                            try {
                                id = B3WorldPort.getBodyIdForTest(scene.worldId(), index);
                            } catch (IllegalArgumentException missing) {
                                continue;
                            }
                            ++live;
                            for (int value : B3WorldPort.getBodyStateBitsForTest(scene.worldId(), index)) {
                                integer(expected, value, context + " body=" + index);
                            }
                            b3MassData mass = b3Body_GetMassData(id);
                            scalar(expected, mass.mass, context);
                            vector(expected, mass.center, context);
                            vector(expected, mass.inertia.cx, context);
                            vector(expected, mass.inertia.cy, context);
                            vector(expected, mass.inertia.cz, context);
                        }
                    }
                    if (scenario == 1) {
                        for (int i = 0; i < 3; ++i) {
                            if (frame == 1 + 4 * i && b3Body_IsValid(debris[i])) {
                                b3Body_SetTransform(debris[i],
                                        b3OffsetPos(b3Body_GetPosition(scene.focusBody()),
                                                new b3Vec3(0, 0.5f, 0)),
                                        b3Quat_identity);
                            }
                        }
                        if (frame == 30) {
                            b3Body_SetTransform(scene.focusBody(), new b3Pos(79.7f, 1, 0), b3Quat_identity);
                        }
                    }
                    scene.step();
                }
            }
        }
        assertFalse(expected.hasRemaining());
    }

    private static void vector(ByteBuffer b, b3Vec3 v, String context) {
        scalar(b, v.x, context);
        scalar(b, v.y, context);
        scalar(b, v.z, context);
    }

    private static void scalar(ByteBuffer b, float value, String context) {
        integer(b, Float.floatToRawIntBits(value), context);
    }

    private static void integer(ByteBuffer b, int actual, String context) {
        assertEquals(b.getInt(), actual, context);
    }
}
