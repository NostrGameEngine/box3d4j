// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3MulSV;

import org.ngengine.box3d4j.b3Vec3;

/**
 * A triangle fan with deterministic jitter and optional concentric outer rings.
 */
abstract class GhostFan extends GhostRun {
    float slopeDegrees;
    float jitter;
    b3Vec3 hub;
    b3Vec3[] ring;

    GhostFan(WorldDebugHooks hooks) {
        super(hooks);
    }
    abstract float height(float radius, float angle, int i);
    final void fan(int count, int rings, float spacing) {
        seed = 12345;
        b3Vec3[] vertices = new b3Vec3[1 + rings * count];
        hub = new b3Vec3(0, height(0, 0, 0), 0);
        vertices[0] = hub;
        ring = new b3Vec3[count];
        for (int i = 0; i < count; i++) {
            float angle = 2 * B3_PI * (i + jitter * (nextUnit() - 0.5f)) / count;
            for (int k = 1; k <= rings; k++) {
                float r = k * spacing;
                b3Vec3 v = b3MulSV(r, direction(angle));
                v.y = height(r, angle, i);
                vertices[1 + (k - 1) * count + i] = v;
                if (k == 1) {
                    ring[i] = v;
                }
            }
        }
        int[] indices = new int[3 * count * (2 * rings - 1)];
        int cursor = 0;
        for (int i = 0; i < count; i++) {
            cursor = up(vertices, indices, cursor, 0, 1 + i, 1 + (i + 1) % count);
        }
        for (int k = 1; k < rings; k++) {
            for (int i = 0; i < count; i++) {
                int a = 1 + (k - 1) * count + i;
                int b = 1 + (k - 1) * count + (i + 1) % count;
                int c = b + count;
                int d = a + count;
                boolean forward = ((i + k) & 1) != 0;
                cursor = up(vertices, indices, cursor, a, b, forward ? c : d);
                cursor = up(vertices, indices, cursor, forward ? a : b, c, d);
            }
        }
        createGround(vertices, indices);
    }

    private static int up(b3Vec3[] v, int[] out, int n, int a, int b, int c) {
        boolean flip = normal(v[a], v[b], v[c]).y < 0;
        out[n] = a;
        out[n + 1] = flip ? c : b;
        out[n + 2] = flip ? b : c;
        return n + 3;
    }
}
