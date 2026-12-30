package org.ngengine.box3d4j.samples;

/**
 * Direct release-size port of Benchmark / Candy Cups.
 */
public final class BenchmarkCandyCups {
    private BenchmarkCandyCups() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return BenchmarkStackingSupport.createScene(BenchmarkStackingSupport.Kind.CANDY_CUPS, hooks);
    }

    public static SampleResult run(int steps) {
        return BenchmarkStackingSupport.run(BenchmarkStackingSupport.Kind.CANDY_CUPS, steps);
    }
}
