package org.ngengine.box3d4j.debugger;

import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_GetProfile;

import java.util.Locale;
import org.ngengine.box3d4j.B3SolverDiagnostics;
import org.ngengine.box3d4j.b3Counters;
import org.ngengine.box3d4j.b3Profile;
import org.ngengine.box3d4j.samples.BenchmarkLargePyramid;
import org.ngengine.box3d4j.samples.BenchmarkManyPyramids;
import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.WorldDebugHooks;

/**
 * Repeatable, renderer-free profile of the workload used by the viewer.
 */
public final class LargePyramidProfiler {
    private LargePyramidProfiler() {
    }

    public static void main(String[] args) {
        int workers = integerArgument(args, 0, 4);
        int warmupSteps = integerArgument(args, 1, 30);
        int measuredSteps = integerArgument(args, 2, 120);
        String benchmark = args.length > 3 ? args[3].trim().toLowerCase(Locale.ROOT) : "large";
        if (!benchmark.equals("large") && !benchmark.equals("many")) {
            throw new IllegalArgumentException("benchmark must be large or many");
        }
        try (ViewerTaskScheduler scheduler = new ViewerTaskScheduler(workers);
                SampleScene scene = benchmark.equals("many")
                        ? BenchmarkManyPyramids.createScene(new WorldDebugHooks(null, null, null, scheduler))
                        : BenchmarkLargePyramid
                                .createScene(new WorldDebugHooks(null, null, null, scheduler))) {
            for (int i = 0; i < warmupSteps; ++i) {
                scene.step();
            }

            double stepTotal = 0.0;
            double pairsTotal = 0.0;
            double collideTotal = 0.0;
            double solveTotal = 0.0;
            double sensorsTotal = 0.0;
            long wallStart = System.nanoTime();
            for (int i = 0; i < measuredSteps; ++i) {
                scene.step();
                b3Profile profile = b3World_GetProfile(scene.worldId());
                stepTotal += profile.step;
                pairsTotal += profile.pairs;
                collideTotal += profile.collide;
                solveTotal += profile.solve;
                sensorsTotal += profile.sensors;
            }
            double wallMilliseconds = (System.nanoTime() - wallStart) * 1.0e-6;
            b3Counters counters = b3World_GetCounters(scene.worldId());
            System.out.printf(Locale.ROOT,
                    "%s-pyramid%s backend=%s mode=%s workers=%d warmup=%d measured=%d bodies=%d"
                            + " shapes=%d contacts=%d "
                            + "wall=%.3fms avgWall=%.3fms avgStep=%.3fms pairs=%.3fms "
                            + "collide=%.3fms solve=%.3fms sensors=%.3fms%n",
                    benchmark, benchmark.equals("many") ? "s" : "", B3SolverDiagnostics.backendId(),
                    B3SolverDiagnostics.backendMode(), workers, warmupSteps, measuredSteps,
                    counters.bodyCount, counters.shapeCount,
                    counters.contactCount, wallMilliseconds, wallMilliseconds / measuredSteps,
                    stepTotal / measuredSteps, pairsTotal / measuredSteps,
                    collideTotal / measuredSteps, solveTotal / measuredSteps,
                    sensorsTotal / measuredSteps);
        }
    }

    private static int integerArgument(String[] args, int index, int fallback) {
        if (index >= args.length) {
            return fallback;
        }
        int value = Integer.parseInt(args[index]);
        if (value < 0 || index == 0 && value == 0) {
            throw new IllegalArgumentException("arguments must be non-negative and workers positive");
        }
        return value;
    }
}
