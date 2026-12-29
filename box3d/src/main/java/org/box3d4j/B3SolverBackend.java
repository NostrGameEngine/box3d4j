package org.box3d4j;

/**
 * Internal solver service-provider contract. Implementations live in separate Gradle modules so
 * the Java 11 core never links against the incubating Vector API.
 */
public interface B3SolverBackend {
    /**
     * Stable backend identifier used by {@code -Psolver} and {@code box3d4j.solver}.
     * @return {@code scalar}, {@code simd}, or another registered provider identifier
     */
    String id();

    /**
     * Human-readable implementation mode for diagnostics and benchmark reports. This is separate
     * from {@link #id()} because a backend may select a platform-specific kernel at runtime.
     *
     * @return a stable, whitespace-free mode description
     */
    default String implementationMode() {
        return id();
    }

    /** Resets any recyclable per-step backend storage before graph colors are prepared. */
    void beginStep();

    /**
     * Indicates that this backend can keep solver body state in the common Java 11 primitive-array
     * store for an entire contact-only step.
     *
     * @return true when {@link #prepareContacts} can consume the persistent body store
     */
    default boolean supportsPersistentBodyStore() {
        return false;
    }

    /**
     * Indicates that convex graph-color contacts can be handed to this backend before the common
     * scalar constraint representation is populated. This keeps the Java 11 core as the owner of
     * contact/body lifetime while allowing a wide backend to prepare its native layout directly
     * from manifolds, matching upstream's {@code b3PrepareContacts_Convex} path.
     *
     * @return true when wide contacts may use the deferred/raw fields on
     *         {@link B3WorldPort.ContactConstraint}
     */
    default boolean supportsDirectWidePreparation() {
        return false;
    }

    /**
     * Number of independent graph-color contacts consumed by one wide batch. The Java 11 core
     * uses this only for task-range alignment; Vector API types remain confined to the provider.
     *
     * @return number of independent contacts in one provider batch
     */
    default int wideWidth() {
        return 4;
    }

    /**
     * Gives an optimized provider the opportunity to integrate one body range in the persistent
     * primitive store. The common Java 11 implementation remains the behavioral fallback, so this
     * hook does not expose any Vector API type through the core SPI.
     *
     * @param world world containing the integration settings
     * @param states ordinary solver states used by the scalar fallback
     * @param bodyStore persistent primitive-array body state
     * @param h substep duration
     * @param start first body index, inclusive
     * @param end last body index, exclusive
     * @return true when the provider completed the whole range
     */
    default boolean integrateVelocities(B3WorldPort.WorldSlot world,
                                        B3WorldPort.SolverState[] states,
                                        B3WorldPort.SolverBodyStore bodyStore,
                                        float h,
                                        int start,
                                        int end) {
        return false;
    }

    /**
     * Gives an optimized provider the opportunity to integrate positions and rotations in the
     * persistent primitive store.
     *
     * @param world world containing the integration settings
     * @param states ordinary solver states used by the scalar fallback
     * @param bodyStore persistent primitive-array body state
     * @param h substep duration
     * @param dt complete world-step duration
     * @param start first body index, inclusive
     * @param end last body index, exclusive
     * @return true when the provider completed the whole range
     */
    default boolean integratePositions(B3WorldPort.WorldSlot world,
                                       B3WorldPort.SolverState[] states,
                                       B3WorldPort.SolverBodyStore bodyStore,
                                       float h,
                                       float dt,
                                       int start,
                                       int end) {
        return false;
    }

    /**
     * Converts one graph color into the representation consumed by this backend. The returned
     * object is transient for the current world step, but implementations may recycle its storage
     * between steps.
     *
     * @param bodyStore persistent per-world primitive-array body state
     * @param useBodyStore whether this step selected the persistent SoA path
     * @param constraints exact-size contact array for one graph color
     * @return backend-owned representation consumed by the remaining solver callbacks
     */
    Object prepareContacts(B3WorldPort.SolverBodyStore bodyStore,
                           boolean useBodyStore,
                           B3WorldPort.ContactConstraint[] constraints);

    /**
     * Populates a disjoint range of a representation returned by {@link #prepareContacts}. Scalar
     * providers are already prepared by the common core and therefore use the default no-op. Wide
     * providers use this hook so direct SoA preparation participates in the solver worker stages,
     * as it does in upstream Box3D.
     *
     * @param prepared backend-owned representation returned by {@link #prepareContacts}
     * @param start first constraint index, inclusive
     * @param end last constraint index, exclusive
     */
    default void prepareContactRange(Object prepared, int start, int end) {
    }

    void warmStartContacts(Object prepared, int start, int end);

    void solveContacts(B3WorldPort.WorldSlot world,
                       Object prepared,
                       int start,
                       int end,
                       float inverseStep,
                       boolean useBias);

    void applyRestitution(B3WorldPort.WorldSlot world,
                          Object prepared,
                          int start,
                          int end);

    void storeImpulses(Object prepared, int start, int end);
}
