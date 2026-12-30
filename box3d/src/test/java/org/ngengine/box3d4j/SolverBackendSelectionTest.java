package org.ngengine.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

final class SolverBackendSelectionTest {
    @Test
    void loadsTheBackendRequestedForTheTestJvm() {
        assertEquals(System.getProperty("box3d4j.solver", "scalar"),
                B3SolverDiagnostics.backendId());
        assertTrue(!B3SolverDiagnostics.backendMode().isBlank());
        if (B3SolverDiagnostics.backendId().equals("simd")) {
            String setting = System.getProperty("box3d4j.simd.vectorWide",
                    System.getProperty("box3d4j.simd.vectorNormal", "auto"));
            boolean vector = setting.equalsIgnoreCase("true") || setting.equalsIgnoreCase("on")
                    || setting.equalsIgnoreCase("force");
            if (setting.equalsIgnoreCase("auto")) {
                vector = true;
            }
            String expected = vector ? "persistent-soa+vector-wide+vector-bodies"
                    : "persistent-soa+scalar-normal";
            String bits = System.getProperty("box3d4j.simd.vectorBits", "auto");
            boolean vector256 = B3SolverDiagnostics.backendMode().contains("+vector-256");
            if (vector && bits.equals("128")) {
                assertTrue(!vector256);
            }
            if (vector && bits.equals("256")) {
                assertTrue(vector256);
            }
            if (vector256) {
                expected += "+vector-256";
            }
            if (Boolean.parseBoolean(System.getProperty("box3d4j.simd.unsafeBodyAccess", "false"))) {
                expected += "+unsafe-body";
            }
            assertEquals(expected, B3SolverDiagnostics.backendMode());
        }
    }
}
