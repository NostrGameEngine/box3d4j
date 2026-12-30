// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3World_GetGravity;

import org.ngengine.box3d4j.b3Vec3;

/**
 * Measures specific energy loss and the vertical speed inferred from successive heights.
 */
abstract class GhostRun extends GhostSample {
    static final class Run {
        float energy;
        float kinetic;
        float loss;
        float peak = -Float.MAX_VALUE;
        int ghosts;
        int vertices;
    }
    float lastHeight;

    GhostRun(WorldDebugHooks hooks) {
        super(hooks);
    }

    final Run start() {
        Run run = new Run();
        run.energy = getSpecificEnergy(probeId, b3World_GetGravity(world));
        run.kinetic = getSpecificKinetic(probeId);
        return run;
    }

    final void finish(Run run) {
        float lost = run.energy - getSpecificEnergy(probeId, b3World_GetGravity(world));
        run.loss = run.kinetic > 0 ? 100 * lost / run.kinetic : 0;
    }

    final float verticalSpeed(float y, float dt) {
        float v = dt > 0 ? (y - lastHeight) / dt : 0;
        lastHeight = y;
        return v;
    }

    static b3Vec3 direction(float radians) {
        return new b3Vec3((float) Math.cos(radians), 0, (float) Math.sin(radians));
    }

    final b3Vec3 origin(float distance, b3Vec3 d) {
        return b3MulAdd(b3MulSV(-distance, d), offset, new b3Vec3(-d.z, 0, d.x));
    }
}
