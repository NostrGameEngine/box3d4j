package org.ngengine.box3d4j.samples;

/**
 * Direct release-size port of Benchmark / Falling Boxes.
 */
public final class BenchmarkFallingBoxes {
    private BenchmarkFallingBoxes() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return BenchmarkStackingSupport.createScene(BenchmarkStackingSupport.Kind.FALLING_BOXES, hooks);
    }

    public static SampleResult run(int steps) {
        return BenchmarkStackingSupport.run(BenchmarkStackingSupport.Kind.FALLING_BOXES, steps);
    }
}
