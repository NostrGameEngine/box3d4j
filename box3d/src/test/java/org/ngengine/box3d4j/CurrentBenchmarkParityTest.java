package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetMassData;
import static org.ngengine.box3d4j.B3.b3World_GetAwakeBodyCount;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_SetWorkerCount;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.security.MessageDigest;
import java.util.List;
import java.util.function.Supplier;
import org.ngengine.box3d4j.samples.BenchmarkMeshDrop;
import org.ngengine.box3d4j.samples.BenchmarkSleep;
import org.ngengine.box3d4j.samples.BenchmarkSpinner;
import org.ngengine.box3d4j.samples.BenchmarkVillage;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

/**
 * Exact whole-frame native traces of release-size mesh, overflow, sleep and compound workloads.
 */
final class CurrentBenchmarkParityTest {
    @Test
    void nativeReleaseBenchmarksMatchWithOneWorker() throws Exception {
        verify(1);
    }

    @Test
    void nativeReleaseBenchmarksMatchWithFourWorkers() throws Exception {
        verify(4);
    }

    private static void verify(int workers) throws Exception {
        ByteBuffer expected;
        try (InputStream input = CurrentBenchmarkParityTest.class
                .getResourceAsStream("current-benchmarks.bin")) {
            assertNotNull(input);
            expected = ByteBuffer.wrap(input.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        List<Supplier<SampleScene>> factories = List.of(BenchmarkMeshDrop::createScene,
                BenchmarkSpinner::createScene, BenchmarkSleep::createScene, BenchmarkVillage::createScene);
        MessageDigest digest = MessageDigest.getInstance("SHA-256");
        ByteBuffer buffer = ByteBuffer.allocate(104).order(ByteOrder.LITTLE_ENDIAN);
        int index = 0;
        for (Supplier<SampleScene> factory : factories) {
            try (SampleScene scene = factory.get()) {
                b3World_SetWorkerCount(scene.worldId(), workers);
                for (int frame = 0; frame <= 180; ++frame) {
                    if (frame == 0 || frame == 1 || frame == 10 || frame == 60 || frame == 180) {
                        String context = "scene=" + index + " frame=" + frame + " workers=" + workers;
                        b3Counters c = b3World_GetCounters(scene.worldId());
                        buffer.clear();
                        for (int value : new int[] { frame, c.bodyCount, c.shapeCount, c.jointCount,
                                c.contactCount, b3World_GetAwakeBodyCount(scene.worldId()) }) {
                            assertEquals(expected.getInt(), value, context);
                            buffer.putInt(value);
                        }
                        digest.update(buffer.array(), 0, buffer.position());
                        for (int bodyIndex = 0; bodyIndex < c.bodyCount; ++bodyIndex) {
                            b3BodyId body = B3WorldPort.getBodyIdForTest(scene.worldId(), bodyIndex);
                            buffer.clear();
                            for (int value : B3WorldPort.getBodyStateBitsForTest(scene.worldId(),
                                    bodyIndex)) {
                                buffer.putInt(value);
                            }
                            b3MassData mass = b3Body_GetMassData(body);
                            buffer.putFloat(mass.mass);
                            vector(buffer, mass.center);
                            vector(buffer, mass.inertia.cx);
                            vector(buffer, mass.inertia.cy);
                            vector(buffer, mass.inertia.cz);
                            assertEquals(104, buffer.position());
                            digest.update(buffer.array());
                        }
                        byte[] hash = new byte[32];
                        expected.get(hash);
                        assertArrayEquals(hash, digest.digest(), context);
                    }
                    scene.step();
                }
            }
            ++index;
        }
        assertFalse(expected.hasRemaining());
    }

    private static void vector(ByteBuffer b, b3Vec3 v) {
        b.putFloat(v.x).putFloat(v.y).putFloat(v.z);
    }
}
