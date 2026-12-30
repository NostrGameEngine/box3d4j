package org.ngengine.box3d4j.samples;

/**
 * Direct release-size port of Benchmark / Wide Pyramid.
 */
public final class BenchmarkWidePyramid {
    private BenchmarkWidePyramid() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return BenchmarkStackingSupport.createScene(BenchmarkStackingSupport.Kind.WIDE_PYRAMID, hooks);
    }

    public static SampleResult run(int steps) {
        return BenchmarkStackingSupport.run(BenchmarkStackingSupport.Kind.WIDE_PYRAMID, steps);
    }
}
