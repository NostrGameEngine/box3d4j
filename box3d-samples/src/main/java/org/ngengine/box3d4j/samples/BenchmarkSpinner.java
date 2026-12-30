package org.ngengine.box3d4j.samples;

/**
 * Current release-size native benchmark setup shared by headless and graphical hosts.
 */
public final class BenchmarkSpinner {
    private BenchmarkSpinner() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return CurrentBenchmarkSupport.create(CurrentBenchmarkSupport.Kind.SPINNER, hooks);
    }

    public static SampleResult run(int steps) {
        return CurrentBenchmarkSupport.run(CurrentBenchmarkSupport.Kind.SPINNER, steps);
    }
}
