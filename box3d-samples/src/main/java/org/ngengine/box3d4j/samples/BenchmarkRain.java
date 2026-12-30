package org.ngengine.box3d4j.samples;

/**
 * Direct release-size port of Benchmark / Rain.
 */
public final class BenchmarkRain {
    private BenchmarkRain() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return BenchmarkWorldSupport.createScene(BenchmarkWorldSupport.Kind.RAIN, hooks);
    }

    public static SampleResult run(int steps) {
        return BenchmarkWorldSupport.run(BenchmarkWorldSupport.Kind.RAIN, steps);
    }
}
