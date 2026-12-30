package org.ngengine.box3d4j.samples;

/**
 * Direct release-size port of Benchmark / Large Pyramid.
 */
public final class BenchmarkLargePyramid {
    private BenchmarkLargePyramid() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return BenchmarkStackingSupport.createScene(BenchmarkStackingSupport.Kind.LARGE_PYRAMID, hooks);
    }

    public static SampleResult run(int steps) {
        return BenchmarkStackingSupport.run(BenchmarkStackingSupport.Kind.LARGE_PYRAMID, steps);
    }
}
