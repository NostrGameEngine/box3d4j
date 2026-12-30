// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.ngengine.box3d4j.b3MeshData;
import org.junit.jupiter.api.Test;

/**
 * Same pose count and per-surface budgets as the native MeshGhostOracle test.
 */
final class GhostOracleTest {
    @Test
    void meshGhostOracle() {
        for (int scene = 0; scene < 8; scene++) {
            b3MeshData mesh = GhostOracle.createOracleMesh(scene);
            try {
                GhostOracle.OracleScan scan = GhostOracle.scanGhostOracle(mesh, scene, 500);
                String label = "Scene " + scene + ", valid " + scan.validCount + ", raw " + scan.rawGhostPoses
                        + ", ghosts " + scan.ghostPoses + ", missed " + scan.missedPoses;
                assertTrue(scan.validCount > 250, label);
                assertTrue(scan.rawGhostPoses > 0, label);
                assertTrue(scan.ghostPoses <= (scene == 7 ? 1 : 0), label);
                assertEquals(0, scan.missedPoses, label);
            } finally {
                b3DestroyMesh(mesh);
            }
        }
    }
}
