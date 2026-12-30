package org.ngengine.box3d4j.samples;

/**
 * Direct release-size port of Benchmark / Hull.
 */
public final class BenchmarkHull {
    private BenchmarkHull() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return BenchmarkQuerySupport.createScene(BenchmarkQuerySupport.Kind.HULL, hooks);
    }

    public static SampleResult run(int steps) {
        return BenchmarkQuerySupport.run(BenchmarkQuerySupport.Kind.HULL, steps);
    }
}
