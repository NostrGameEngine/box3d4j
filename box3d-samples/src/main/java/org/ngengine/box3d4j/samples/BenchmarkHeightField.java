package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Benchmark / Height Field.
 */
public final class BenchmarkHeightField {
    private BenchmarkHeightField() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return BenchmarkQuerySupport.createScene(BenchmarkQuerySupport.Kind.HEIGHT_FIELD, hooks);
    }

    public static SampleResult run(int steps) {
        return BenchmarkQuerySupport.run(BenchmarkQuerySupport.Kind.HEIGHT_FIELD, steps);
    }
}
