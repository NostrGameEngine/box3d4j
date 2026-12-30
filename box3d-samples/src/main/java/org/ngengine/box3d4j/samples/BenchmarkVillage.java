package org.ngengine.box3d4j.samples;

/**
 * Current release-size native benchmark setup shared by headless and graphical hosts.
 */
public final class BenchmarkVillage {
    private BenchmarkVillage() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return CurrentBenchmarkSupport.create(CurrentBenchmarkSupport.Kind.VILLAGE, hooks);
    }

    public static SampleResult run(int steps) {
        return CurrentBenchmarkSupport.run(CurrentBenchmarkSupport.Kind.VILLAGE, steps);
    }
}
