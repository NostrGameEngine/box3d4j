package org.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

/**
 * Checks both the TOI step and the next solver preparation. Step nine skips solving,
 * so the narrow phase must update recycled separations itself.
 */
final class RecycledContactParityTest {
    @Test
    void simultaneousImpactsAndSubsequentRestMatchBox3D() throws IOException {
        List<String> expected = Files.readAllLines(Path.of("tools/parity/box3d_recycle_804557e.txt"));
        int row = 0;
        for (int kind = 0; kind < 9; ++kind) {
            b3WorldDef wd = B3.b3DefaultWorldDef();
            wd.useCurrentRevision = true;
            wd.enableSleep = false;
            b3WorldId world = B3.b3CreateWorld(wd);
            try {
                if (kind >= 6) {
                    B3.b3World_SetContactRecycleDistance(world, 0);
                }
                b3BodyDef bd = B3.b3DefaultBodyDef();
                b3BodyId ground = B3.b3CreateBody(world, bd);
                b3ShapeDef sd = B3.b3DefaultShapeDef();
                if (kind % 3 == 0) {
                    B3.b3CreateHullShape(ground, sd, B3.b3MakeBoxHull(50, 0.5f, 50).base);
                } else if (kind % 3 == 1) {
                    B3.b3CreateMeshShape(ground, sd, B3.b3CreateGridMesh(16, 16, 2, 1, true),
                            new b3Vec3(1, 1, 1));
                } else {
                    B3.b3CreateHeightFieldShape(ground, sd,
                            B3.b3CreateGrid(17, 17, new b3Vec3(2, 1, 2), false));
                }
                b3BoxHull cube = B3.b3MakeBoxHull(0.2f, 0.2f, 0.2f);
                b3BodyId[] bodies = new b3BodyId[11];
                for (int i = 0; i < bodies.length; ++i) {
                    bd.type = B3.b3_dynamicBody;
                    float x = i * 2 + (kind % 3 == 2 ? 0.25f : -9.75f);
                    float y = kind < 6 ? 2 : kind == 6 ? 0.699f : 0.199f;
                    bd.position = new b3Pos(x, y, 0.25f);
                    bd.linearVelocity.y = kind < 6 ? -240 + 3 * i : 0;
                    bodies[i] = B3.b3CreateBody(world, bd);
                    if (kind < 3) {
                        B3.b3CreateSphereShape(bodies[i], sd, new b3Sphere(new b3Vec3(), 0.2f));
                    } else {
                        B3.b3CreateHullShape(bodies[i], sd, cube.base);
                    }
                }
                for (int step = 0; step < 32; ++step) {
                    B3.b3World_Step(world, step == 9 ? 0 : 1.0f / 60, 4);
                    b3Counters c = B3.b3World_GetCounters(world);
                    StringBuilder trace = new StringBuilder();
                    trace.append(kind).append(' ').append(step).append(' ').append(c.contactCount)
                            .append(' ').append(c.recycledContactCount)
                            .append(' ').append(c.awakeContactCount)
                            .append(' ').append(c.satCallCount).append(' ').append(c.satCacheHitCount);
                    for (int count : c.manifoldCounts) {
                        trace.append(' ').append(count);
                    }
                    for (b3BodyId body : bodies) {
                        float y = B3.b3Body_GetPosition(body).y;
                        float vy = B3.b3Body_GetLinearVelocity(body).y;
                        trace.append(String.format(Locale.ROOT, " %08x %08x", Float.floatToRawIntBits(y),
                                Float.floatToRawIntBits(vy)));
                    }
                    assertEquals(expected.get(row++), trace.toString());
                }
            } finally {
                B3.b3DestroyWorld(world);
            }
        }
        assertEquals(expected.size(), row);
    }
}
