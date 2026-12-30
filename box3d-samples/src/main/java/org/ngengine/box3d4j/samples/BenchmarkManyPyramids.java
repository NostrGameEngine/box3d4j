package org.ngengine.box3d4j.samples;

/**
 * Direct release-size port of Benchmark / Many Pyramids.
 */
public final class BenchmarkManyPyramids {
    private BenchmarkManyPyramids() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return BenchmarkStackingSupport.createScene(BenchmarkStackingSupport.Kind.MANY_PYRAMIDS, hooks);
    }

    public static SampleResult run(int steps) {
        return BenchmarkStackingSupport.run(BenchmarkStackingSupport.Kind.MANY_PYRAMIDS, steps);
    }
}
