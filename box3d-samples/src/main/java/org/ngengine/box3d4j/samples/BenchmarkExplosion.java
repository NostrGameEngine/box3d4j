package org.ngengine.box3d4j.samples;

/**
 * Direct release-size port of Benchmark / Explosion.
 */
public final class BenchmarkExplosion {
    private BenchmarkExplosion() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return BenchmarkQuerySupport.createScene(BenchmarkQuerySupport.Kind.EXPLOSION, hooks);
    }

    public static SampleResult run(int steps) {
        return BenchmarkQuerySupport.run(BenchmarkQuerySupport.Kind.EXPLOSION, steps);
    }
}
