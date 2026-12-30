package org.ngengine.box3d4j.samples;

/**
 * Direct release-size port of Benchmark / Falling Trees.
 */
public final class BenchmarkFallingTrees {
    private BenchmarkFallingTrees() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return BenchmarkWorldSupport.createScene(BenchmarkWorldSupport.Kind.FALLING_TREES, hooks);
    }

    public static SampleResult run(int steps) {
        return BenchmarkWorldSupport.run(BenchmarkWorldSupport.Kind.FALLING_TREES, steps);
    }
}
