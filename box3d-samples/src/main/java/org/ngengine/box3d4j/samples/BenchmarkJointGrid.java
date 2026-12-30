package org.ngengine.box3d4j.samples;

/**
 * Direct release-size port of Benchmark / Joint Grid.
 */
public final class BenchmarkJointGrid {
    private BenchmarkJointGrid() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return BenchmarkStackingSupport.createScene(BenchmarkStackingSupport.Kind.JOINT_GRID, hooks);
    }

    public static SampleResult run(int steps) {
        return BenchmarkStackingSupport.run(BenchmarkStackingSupport.Kind.JOINT_GRID, steps);
    }
}
