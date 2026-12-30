package org.ngengine.box3d4j.samples;

/**
 * Direct release-size port of Benchmark / Washer.
 */
public final class BenchmarkWasher {
    private BenchmarkWasher() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return BenchmarkWorldSupport.createScene(BenchmarkWorldSupport.Kind.WASHER, hooks);
    }

    public static SampleResult run(int steps) {
        return BenchmarkWorldSupport.run(BenchmarkWorldSupport.Kind.WASHER, steps);
    }
}
