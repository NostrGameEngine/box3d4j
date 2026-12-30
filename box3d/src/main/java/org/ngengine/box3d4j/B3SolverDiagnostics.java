package org.ngengine.box3d4j;

/**
 * Diagnostics used by parity tests and the standalone solver benchmark.
 */
public final class B3SolverDiagnostics {
    private B3SolverDiagnostics() {
    }

    public static String backendId() {
        return B3WorldPort.solverBackendId();
    }

    /**
     * Returns the concrete kernel selected by the backend on this JVM and architecture.
     *
     * @return the whitespace-free backend mode
     */
    public static String backendMode() {
        return B3WorldPort.solverBackendMode();
    }

    /**
     * Returns whether the most recent world step used persistent primitive-array body state.
     *
     * @param worldId world to inspect
     * @return true when the persistent SoA path owned the most recent solver step
     */
    public static boolean usedPersistentBodyStore(b3WorldId worldId) {
        return B3WorldPort.usedPersistentBodyStoreForTest(worldId);
    }

    /**
     * Returns the number of capacity-growth events in the world's persistent body store.
     *
     * @param worldId world to inspect
     * @return monotonically increasing growth generation
     */
    public static int bodyStoreGeneration(b3WorldId worldId) {
        return B3WorldPort.solverBodyStoreGenerationForTest(worldId);
    }

    public static long worldStateHash(b3WorldId worldId) {
        return B3WorldPort.getWorldStateHashForTest(worldId);
    }
}
