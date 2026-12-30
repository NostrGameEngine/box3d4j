// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * A PEEL cylinder slides lengthwise along an internal edge of the strip.
 */
final class GhostCourseTest {
    @Test
    void meshPeelCylinder() {
        GhostScenarios sample =
                new GhostScenarios(null, GhostScenarios.GHOST_INTERNAL, GhostScenarios.GHOST_CYLINDER, 2);
        try (SampleScene scene = sample.scene("peel-cylinder")) {
            for (int step = 0; step < 900; step++) {
                scene.step(1f / 60, 4);
            }
            assertEquals(0, sample.ghosts());
            assertTrue(sample.runs() >= 1);
        }
    }
}
