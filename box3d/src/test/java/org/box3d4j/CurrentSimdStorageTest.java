package org.box3d4j;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import java.lang.reflect.Method;
import java.util.concurrent.FutureTask;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.Test;

final class CurrentSimdStorageTest {
    @Test
    void groupedManifoldStorageIsBoundedAndReusedAcrossPreparations() throws Exception {
        assumeTrue(B3SolverDiagnostics.backendMode().contains("vector-wide"));
        // A fresh owner isolates the capacity budget from earlier, larger worlds in this JVM.
        FutureTask<Void> task = new FutureTask<>(() -> {
            B3SolverBackend backend = B3SolverBackends.load();
            B3WorldPort.ContactConstraint[] contacts = new B3WorldPort.ContactConstraint[16];
            int totalMeshManifolds = 0;
            int maximum = 16;
            for (int i = 0; i < contacts.length; i++) {
                B3WorldPort.ContactConstraint contact = new B3WorldPort.ContactConstraint();
                contact.current = true;
                contact.wide = true;
                contact.directWide = true;
                contact.meshContact = i >= 3;
                contact.invIA = new b3Matrix3();
                contact.invIB = new b3Matrix3();
                contact.softness = new B3WorldPort.Softness(0, 1, 0);
                contact.warmStartScale = 1;
                int count = i < 3 ? 1 : (i - 3) % 4 == 0 ? maximum : 1;
                if (contact.meshContact) {
                    totalMeshManifolds += count;
                }
                contact.sourceManifolds = new b3Manifold[count];
                for (int j = 0; j < count; j++) {
                    contact.sourceManifolds[j] = new b3Manifold();
                    contact.sourceManifolds[j].pointCount = 1;
                    contact.sourceManifolds[j].normal.y = 1;
                }
                contacts[i] = contact;
            }
            Class<?> engine = Class.forName("org.box3d4j.B3CurrentSimdContacts");
            Method storage = engine.getDeclaredMethod("storageForTest", Object.class);
            storage.setAccessible(true);
            backend.beginStep();
            Object first = backend.prepareContacts(null, false, contacts);
            long[] before = (long[]) storage.invoke(null, first);
            int width = backend.wideWidth();
            assertEquals(3, before[4]);
            assertEquals(13, before[5]);
            assertEquals(width, before[0]);
            assertTrue(before[1] <= totalMeshManifolds + (width - 1) * maximum,
                    "grouping must bound unused manifold lanes");
            backend.beginStep();
            Object second = backend.prepareContacts(null, false, contacts);
            assertSame(first, second);
            assertArrayEquals(before, (long[]) storage.invoke(null, second),
                    "unchanged batches must reuse their persistent manifold arrays");
            return null;
        });
        Thread owner = new Thread(task, "current-simd-storage-test");
        owner.start();
        task.get(30, TimeUnit.SECONDS);
        owner.join();
    }
}
