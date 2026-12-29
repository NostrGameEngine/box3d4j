package org.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

/**
 * Compares task order, deferred joins, counters and raw body state with Box3D 804557e.
 */
final class StagedStepParityTest {
    @Test
    void comparePushAndPull() throws IOException {
        List<String> rows = new ArrayList<>();
        for (int workers : new int[] { 1, 4 }) {
            for (int bodies : new int[] { 0, 1, 2, 25 }) {
                trace(rows, workers, bodies, false);
                trace(rows, workers, bodies, true);
            }
        }
        List<String> expected = Files.readAllLines(Path.of("tools/parity/box3d_stages_804557e.txt"));
        assertEquals(expected.size(), rows.size());
        for (int i = 0; i < rows.size(); ++i) {
            assertEquals(expected.get(i), rows.get(i));
        }
    }

    private static void trace(List<String> rows, int workers, int bodies, boolean push) {
        b3WorldDef def = B3.b3DefaultWorldDef();
        def.workerCount = workers;
        def.enableStagedStep = push;
        b3WorldId world = B3.b3CreateWorld(def);
        try {
            b3BodyDef bd = B3.b3DefaultBodyDef();
            b3ShapeDef shape = B3.b3DefaultShapeDef();
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 1);
            b3BodyId body = B3.b3CreateBody(world, bd);
            B3.b3CreateSphereShape(body, shape, sphere);
            if (bodies > 1) {
                b3ShapeDef sensor = B3.b3DefaultShapeDef();
                sensor.isSensor = true;
                B3.b3CreateSphereShape(body, sensor, sphere);
            }
            for (int i = 0; i < bodies; ++i) {
                bd.type = B3.b3_dynamicBody;
                bd.position.x = 3.0f * i;
                bd.position.y = bodies == 1 ? 4.0f : 1.99f;
                bd.isBullet = i == 1;
                bd.linearVelocity.x = i == 1 ? 100.0f : 0.0f;
                body = B3.b3CreateBody(world, bd);
                B3.b3CreateSphereShape(body, shape, sphere);
            }
            for (int step = 0; step < 4; ++step) {
                StringBuilder row = new StringBuilder(workers + " " + bodies + " " + (push ? 1 : 0) + " " + step);
                float dt = step == 2 ? 0 : 1.0f / 60;
                if (push) {
                    B3.b3World_Step(world, dt, 4);
                } else {
                    pull(world, dt, row);
                }
                b3Counters c = B3.b3World_GetCounters(world);
                row.append(' ').append(c.taskCount).append(' ').append(c.enqueueCount);
                row.append(' ').append(c.contactCount);
                row.append(String.format(Locale.ROOT, " %08x %08x",
                        Float.floatToRawIntBits(B3.b3Body_GetPosition(body).y),
                        Float.floatToRawIntBits(B3.b3Body_GetLinearVelocity(body).y)));
                rows.add(row.toString());
            }
        } finally {
            B3.b3DestroyWorld(world);
        }
    }

    private static void pull(b3WorldId world, float dt, StringBuilder row) {
        b3TaskBatch batch = B3.b3World_BeginStep(world, dt, 4);
        b3Task deferred = null;
        while (batch.count > 0) {
            row.append(" /");
            for (b3Task task : batch.tasks) {
                row.append(task.type);
                if (task.deferred) {
                    row.append('*');
                    deferred = task;
                }
            }
            for (int i = batch.count - 1; i >= 0; --i) {
                b3Task task = batch.tasks[i];
                if (!task.deferred) {
                    task.fcn.invoke(task.context);
                }
            }
            for (b3Task task : batch.joinTasks) {
                assertSame(deferred, task);
                row.append('+').append(task.type);
                task.fcn.invoke(task.context);
            }
            batch = B3.b3World_ContinueStep(world);
        }
    }
}
