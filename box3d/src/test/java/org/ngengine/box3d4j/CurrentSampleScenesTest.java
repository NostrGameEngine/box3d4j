package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetMassData;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3World_GetAwakeBodyCount;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_SetWorkerCount;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;
import java.util.zip.GZIPInputStream;
import org.ngengine.box3d4j.samples.ClassRing;
import org.ngengine.box3d4j.samples.EdgeCrossing;
import org.ngengine.box3d4j.samples.FoldOut;
import org.ngengine.box3d4j.samples.IssueHeightfield;
import org.ngengine.box3d4j.samples.IssueHugeBox;
import org.ngengine.box3d4j.samples.IssueRestitutionOvershoot;
import org.ngengine.box3d4j.samples.IssueSlideTwistOffCenterShape;
import org.ngengine.box3d4j.samples.IssueThinWallPushOut;
import org.ngengine.box3d4j.samples.IssueWheelStack;
import org.ngengine.box3d4j.samples.OffsetKinematic;
import org.ngengine.box3d4j.samples.RestitutionScenes;
import org.ngengine.box3d4j.samples.SafetyFactor;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.SpinningCapsule;
import org.junit.jupiter.api.Test;

/**
 * Full 61-frame body, mass and counter traces from twenty-two current native sample setups.
 */
final class CurrentSampleScenesTest {
    @Test
    void nativeSampleTracesMatchWithOneWorker() throws Exception {
        verify(1);
    }

    @Test
    void nativeSampleTracesMatchWithFourWorkers() throws Exception {
        verify(4);
    }

    private static void verify(int workers) throws Exception {
        ByteBuffer bytes;
        try (InputStream input = CurrentSampleScenesTest.class
                .getResourceAsStream("current-samples.bin.gz")) {
            assertNotNull(input);
            try (GZIPInputStream gzip = new GZIPInputStream(input)) {
                bytes = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
            }
        }
        List<Supplier<SampleScene>> factories = new ArrayList<>();
        factories.add(SpinningCapsule::createScene);
        factories.add(ClassRing::createScene);
        factories.add(OffsetKinematic::createScene);
        factories.add(IssueHugeBox::createScene);
        factories.add(IssueSlideTwistOffCenterShape::createScene);
        factories.add(FoldOut::createScene);
        factories.add(EdgeCrossing::createScene);
        for (RestitutionScenes.Kind kind : RestitutionScenes.Kind.values()) {
            factories.add(() -> RestitutionScenes.createScene(kind, null));
        }
        factories.add(IssueRestitutionOvershoot::createScene);
        factories.add(IssueHeightfield::createScene);
        factories.add(IssueThinWallPushOut::createScene);
        factories.add(IssueWheelStack::createScene);
        factories.add(SafetyFactor::createScene);
        int index = 0;
        for (Supplier<SampleScene> factory : factories) {
            try (SampleScene scene = factory.get()) {
                b3World_SetWorkerCount(scene.worldId(), workers);
                for (int frame = 0; frame <= 60; ++frame) {
                    String context = "scene=" + index + " frame=" + frame + " workers=" + workers;
                    b3Counters counters = b3World_GetCounters(scene.worldId());
                    integer(bytes, frame, context);
                    integer(bytes, counters.bodyCount, context);
                    integer(bytes, counters.shapeCount, context);
                    integer(bytes, counters.jointCount, context);
                    integer(bytes, counters.contactCount, context);
                    integer(bytes, b3World_GetAwakeBodyCount(scene.worldId()), context);
                    for (int i = 0; i < counters.bodyCount; ++i) {
                        b3BodyId body = B3WorldPort.getBodyIdForTest(scene.worldId(), i);
                        for (int value : B3WorldPort.getBodyStateBitsForTest(scene.worldId(), i)) {
                            integer(bytes, value, context + " body=" + i);
                        }
                        b3MassData mass = b3Body_GetMassData(body);
                        scalar(bytes, mass.mass, context);
                        vector(bytes, mass.center, context);
                        vector(bytes, mass.inertia.cx, context);
                        vector(bytes, mass.inertia.cy, context);
                        vector(bytes, mass.inertia.cz, context);
                    }
                    scene.step();
                }
            }
            ++index;
        }
        assertEquals(22, index);
        assertFalse(bytes.hasRemaining());
    }

    @Test
    void restitutionControlsRebuildBodiesWithinTheSameWorld() {
        for (RestitutionScenes.Kind kind : RestitutionScenes.Kind.values()) {
            try (SampleScene scene = RestitutionScenes.createScene(kind, null)) {
                b3BodyId focus = scene.focusBody();
                b3BodyId previous = new b3BodyId(focus.index1, focus.world0, focus.generation);
                int count = b3World_GetCounters(scene.worldId()).bodyCount;
                SampleControl reset = scene.controls().stream().filter(control -> control.id.equals("reset"))
                        .findFirst().orElseThrow();
                scene.step();
                reset.activate();
                assertFalse(b3Body_IsValid(previous), kind.toString());
                assertTrue(b3Body_IsValid(scene.focusBody()), kind.toString());
                assertEquals(count, b3World_GetCounters(scene.worldId()).bodyCount, kind.toString());
            }
        }
    }

    private static void vector(ByteBuffer bytes, b3Vec3 value, String context) {
        scalar(bytes, value.x, context);
        scalar(bytes, value.y, context);
        scalar(bytes, value.z, context);
    }

    private static void scalar(ByteBuffer bytes, float value, String context) {
        integer(bytes, Float.floatToRawIntBits(value), context);
    }

    private static void integer(ByteBuffer bytes, int actual, String context) {
        int expected = bytes.getInt();
        if (expected != actual) {
            throw new AssertionError(context + " expected="
                    + Integer.toHexString(expected) + " actual=" + Integer.toHexString(actual));
        }
    }
}
